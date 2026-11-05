#pragma once
#include <stdio.h>
#define ESP_LOGE(t, ...) (fprintf(stderr, "E %s: ", t), fprintf(stderr, __VA_ARGS__), fputc('\n', stderr))
