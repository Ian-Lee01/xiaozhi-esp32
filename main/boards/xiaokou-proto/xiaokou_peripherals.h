#pragma once

#include <cstddef>

// Start the board's sensor task and register commands on the shared console.
void StartXiaokouPeripherals();

// M3-B: route an expression request (ASCII id, e.g. "angry") to the vector face engine.
// Thread-safe: the request is consumed by the peripheral task, which owns the FaceEngine.
void XiaokouRequestFaceExpression(const char* expression_id);

// Copy the latest applied face expression id (ASCII) into out; returns false if unknown.
bool XiaokouGetFaceExpression(char* out, size_t capacity);
