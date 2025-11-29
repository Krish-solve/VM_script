#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <string.h>

__declspec(dllexport) int my_special_function(const char *hex_str)
{
    int value = (int)strtol(hex_str, NULL, 16);

    printf("C received HEX string: %s\n", hex_str);
    printf("Converted to int: %d\n", value);

    return value * 2;
}
