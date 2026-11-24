#pragma once
#include <cstdint>
struct TestDwt { uint32_t CYCCNT, CTRL; };
struct TestCoreDebug { uint32_t DEMCR; };
inline TestDwt test_dwt{};
inline TestCoreDebug test_core_debug{};
#define DWT (&test_dwt)
#define CoreDebug (&test_core_debug)
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_CYCCNTENA_Msk 1U
