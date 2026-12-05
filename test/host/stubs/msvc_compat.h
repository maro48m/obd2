// GCC/Clang builtins that MSVC does not provide.
// Force-included (cl /FI) only when building the host tests with MSVC.
#ifndef STUB_MSVC_COMPAT_H
#define STUB_MSVC_COMPAT_H

#ifdef _MSC_VER

static inline int __builtin_popcount(unsigned int v) {
    int count = 0;
    while (v) {
        v &= v - 1;
        count++;
    }
    return count;
}

#endif // _MSC_VER

#endif
