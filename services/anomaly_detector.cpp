#include "anomaly_detector.h"
#include "autoencoder_model.h"
#include "logger.h"
#include <stdio.h>
#include <stdint.h>
#include <cmath>

// TFLM headers from esp-tflite-micro component
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/schema/schema_generated.h"

// --- Scaler constants ---
// hardcoded from scaler.pkl fit on training data (phase 2)
// if retrained on new data, these must be updated to match
static constexpr float TEMP_MIN = 22.5f;
static constexpr float TEMP_MAX = 34.4f;
static constexpr float HUMIDITY_MIN = 37.9f;
static constexpr float HUMIDITY_MAX = 75.1f;
static constexpr float PRESSURE_MIN = 1002.1f;
static constexpr float PRESSURE_MAX = 1016.7f;

// --- Anomaly threshold ---
// 99th percentile reconstruction error (MSE) from thresholds.txt, computed by
// train.py on the float32 Keras model over the training data
// raise this value to reduce false positives; lower it for more sensitivity
static constexpr float ANOMALY_THRESHOLD = 0.007025f;

// number of input/output features: temp, humidity, pressure
static constexpr int NUM_FEATURES = 3;

// --- tensor arena ---
// Static allocation - TFLM never uses malloc, all memory comes from this block
// after validating, trim this down using the arena_used_bytes() value printed in init
static constexpr int TENSOR_ARENA_SIZE = 12 * 1024;
alignas(16) static uint8_t tensor_arena[TENSOR_ARENA_SIZE];

// --- TFLM STATE ---
static const tflite::Model* tflm_model = nullptr;
static tflite::MicroInterpreter* interpreter = nullptr;
static TfLiteTensor* input_tensor = nullptr;
static TfLiteTensor* output_tensor = nullptr;
static bool initialized = false;

// Op resolver - only register ops actually used by this model.
// Verified by parsing autoencoder_int8.tflite: FULLY_CONNECTED (ReLU is fused
// into it, so no separate Relu op), LOGISTIC, and QUANTIZE/DEQUANTIZE at the
// ends because convert.py gave the model float32 input/output.
static tflite::MicroMutableOpResolver<4> resolver;

// --- Helpers ---
static inline float normalize(float value, float min_val, float max_val)
{
    return (value - min_val) / (max_val - min_val);
}

// float -> int8, using the scale/zero_point stored in the model's input tensor
static inline int8_t quantize_to_int8(float value, float scale, int32_t zero_point)
{
    int32_t q = (int32_t)roundf(value / scale) + zero_point;
    if (q < -128) q = -128;
    if (q > 127)  q = 127;
    return (int8_t)q;
}

// int8 -> float, using the scale/zero_point stored in the model's output tensor
static inline float dequantize_from_int8(int8_t q, float scale, int32_t zero_point)
{
    return ((int32_t)q - zero_point) * scale;
}

static bool tensor_type_supported(const TfLiteTensor* t)
{
    return (t->type == kTfLiteInt8 || t->type == kTfLiteFloat32);
}

// --- public API ---
bool anomaly_detector_init()
{
    // Load model from the C array embedded in autoencoder_model.h
    tflm_model = tflite::GetModel(autoencoder_tflite);

    if (tflm_model->version() != TFLITE_SCHEMA_VERSION)
    {
        printf("TFLM: schema mismatch - expected %d, got %d\n",
            TFLITE_SCHEMA_VERSION, (int)tflm_model->version());
        return false;
    }

    // register only the ops this model uses - keeps binary size small
    resolver.AddFullyConnected();
    resolver.AddLogistic();
    resolver.AddQuantize();
    resolver.AddDequantize();

    // construct interpreter in static storage - avoids heap allocation
    static tflite::MicroInterpreter static_interpreter(
        tflm_model, resolver, tensor_arena, TENSOR_ARENA_SIZE);
    interpreter = &static_interpreter;

    // carve the input/output/intermediate tensors out of the arena
    if (interpreter->AllocateTensors() != kTfLiteOk)
    {
        log_message(LOG_ERROR, "anomaly_detector: AllocateTensors failed (arena too small, or the model uses an op that isn't registered)");
        return false;
    }

    input_tensor = interpreter->input(0);
    output_tensor = interpreter->output(0);

    // sanity checks - fail loudly at boot rather than produce garbage later
    if (input_tensor->dims->size != 2 || input_tensor->dims->data[1] != NUM_FEATURES ||
        output_tensor->dims->size != 2 || output_tensor->dims->data[1] != NUM_FEATURES)
    {
        log_message(LOG_ERROR, "anomaly_detector: model input/output shape is not [1, 3]");
        return false;
    }

    if (!tensor_type_supported(input_tensor) || !tensor_type_supported(output_tensor))
    {
        log_message(LOG_ERROR, "anomaly_detector: model tensors must be int8 or float32");
        return false;
    }

    printf("anomaly_detector: arena used %u of %d bytes, input type %d, output type %d\n",
           (unsigned)interpreter->arena_used_bytes(), TENSOR_ARENA_SIZE,
           (int)input_tensor->type, (int)output_tensor->type);

    initialized = true;
    return true;
}

anomaly_result_t anomaly_detector_run(float temp, float humidity, float pressure)
{
    anomaly_result_t result = {0.0f, false};

    if (!initialized)
    {
        return result; // init failed or wasn't called - report "no anomaly" rather than crash
    }

    // order must match the column order used when training the model
    const float features[NUM_FEATURES] = {
        normalize(temp,     TEMP_MIN,     TEMP_MAX),
        normalize(humidity, HUMIDITY_MIN, HUMIDITY_MAX),
        normalize(pressure, PRESSURE_MIN, PRESSURE_MAX),
    };

    // write the input tensor, quantizing if the model expects int8
    for (int i = 0; i < NUM_FEATURES; i++)
    {
        if (input_tensor->type == kTfLiteInt8)
        {
            input_tensor->data.int8[i] = quantize_to_int8(
                features[i], input_tensor->params.scale, input_tensor->params.zero_point);
        }
        else
        {
            input_tensor->data.f[i] = features[i];
        }
    }

    if (interpreter->Invoke() != kTfLiteOk)
    {
        log_message(LOG_ERROR, "anomaly_detector: Invoke failed");
        return result;
    }

    // reconstruction error = mean squared difference between what went in
    // and what the autoencoder reconstructed
    float sum_sq = 0.0f;
    for (int i = 0; i < NUM_FEATURES; i++)
    {
        float reconstructed;
        if (output_tensor->type == kTfLiteInt8)
        {
            reconstructed = dequantize_from_int8(
                output_tensor->data.int8[i], output_tensor->params.scale, output_tensor->params.zero_point);
        }
        else
        {
            reconstructed = output_tensor->data.f[i];
        }

        float diff = features[i] - reconstructed;
        sum_sq += diff * diff;
    }

    result.reconstruction_error = sum_sq / NUM_FEATURES;
    result.is_anomaly = (result.reconstruction_error > ANOMALY_THRESHOLD);
    return result;
}
