// SPDX-License-Identifier: MIT
#pragma once

#define ETL_NO_STL
#define ETL_NO_CHECKS

#if defined(__AVR__) || !defined(__has_include)
#define ETL_USING_STD_NEW 0
#elif !__has_include(<new>)
#define ETL_USING_STD_NEW 0
#else
#define ETL_USING_STD_NEW 1
#endif
