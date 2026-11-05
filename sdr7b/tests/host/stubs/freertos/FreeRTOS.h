#pragma once
typedef int portMUX_TYPE;
#define portMUX_INITIALIZE(x) (*(x) = 0)
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define portMUX_INITIALIZER_UNLOCKED 0
