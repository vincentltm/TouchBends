#pragma once

#define BENDS_ITCM

#if defined(__GNUC__) && !defined(__clang__)
#define BENDS_COLD __attribute__((noinline, optimize("Oz")))
#else
#define BENDS_COLD __attribute__((noinline))
#endif
