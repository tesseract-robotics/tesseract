# xxHash source snapshot

- Upstream: https://github.com/Cyan4973/xxHash
- Release: v0.8.3
- License: BSD-2-Clause; see `LICENSE` and the notice in `xxhash.h`.

This directory contains only `xxhash.h`, verbatim (a `.clang-format` here keeps it unformatted). It is used header-only
(`XXH_INLINE_ALL`) by one translation unit, `geometry/src/content_hash.cpp`, for the 128-bit XXH3 hash behind
`Geometry::getContentHash()`. The version is pinned rather than taken from the system because XXH3-128 output was only
frozen in v0.8.0; older system packages (Ubuntu Focal ships 0.7.3) produce different values.

To update, replace `xxhash.h` with the header of a newer release and update this file.
