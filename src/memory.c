/* SPDX-License-Identifier: MPL-2.0 */
#include <stddef.h>

// GCC can emit calls for aggregate initialization and structure assignment.
// Neither the Classic nor the OS4 module has a C runtime during cold start.
void* memset(void* destination, int value, size_t size)
{
    unsigned char* bytes = destination;

    for (size_t i = 0; i < size; ++i) {
        bytes[i] = (unsigned char)value;
    }

    return destination;
}

void* memcpy(void* destination, const void* source, size_t size)
{
    unsigned char* output = destination;
    const unsigned char* input = source;

    for (size_t i = 0; i < size; ++i) {
        output[i] = input[i];
    }

    return destination;
}
