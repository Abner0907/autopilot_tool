#pragma once

// Qt 5.15 + MSVC 19.38 (VS 2022 17.8) and newer.
//
// qcompilerdetection.h defines
//
//   QT_MAKE_CHECKED_ARRAY_ITERATOR(x, N) stdext::make_checked_array_iterator(x, size_t(N))
//   QT_MAKE_UNCHECKED_ARRAY_ITERATOR(x)  stdext::make_unchecked_array_iterator(x)
//
// for every MSVC, with no version gate and no way to switch it off. MSVC
// 19.38 deleted the whole stdext checked-iterator extension from <xutility>,
// so any template that expands one of those macros fails to compile with
// "error C2653: 'stdext': is not a class or namespace name". In this codebase
// the trigger is QVector<int>::operator== (qvector.h:958), instantiated from
// log_report.cpp; QList and QVarLengthArray have the same comparison
// operators and would trip it just as easily.
//
// Qt 6 fixed this by gating the macros on _MSC_VER < 1938 (QTBUG-118993).
// Qt 5.15 is out of support and will not get the fix, and the Windows CI
// runner tracks the latest MSVC, so the extension is supplied here instead.
//
// Note this is *not* the same thing as the iterator debug level: the
// templates are gone from the toolset outright, so _ITERATOR_DEBUG_LEVEL
// cannot bring them back - and forcing it to 1 in a Release build would give
// this binary a different STL ABI from the prebuilt Qt DLLs it links against.
//
// stdext's checked iterators only ever wrapped a raw pointer with debug-mode
// bounds checking; returning the pointer unchanged is exactly what the
// non-MSVC branch of those Qt macros already compiles to.
//
// Force-included ahead of every translation unit (see CMakeLists.txt) - it
// has to be in scope before any Qt header expands the macros, which rules out
// including it from our own sources.

#if defined(_MSC_VER) && !defined(__clang__) && _MSC_VER >= 1938

#include <cstddef>

namespace stdext
{
template <typename T>
constexpr T* make_checked_array_iterator(T* pointer, std::size_t /*count*/, std::size_t /*index*/ = 0) noexcept
{
  return pointer;
}

template <typename T>
constexpr T* make_unchecked_array_iterator(T* pointer) noexcept
{
  return pointer;
}
}  // namespace stdext

#endif
