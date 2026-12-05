# xxHash is vendored for the geometry content hash (XXH3-128). Header-only and private to Tesseract: it is not installed
# or exported, and no public header includes it. Included as <xxhash/xxhash.h>, so that a system xxhash.h on the include
# path cannot stand in for the pinned version.
add_library(tesseract_xxhash INTERFACE)
add_library(tesseract::xxhash ALIAS tesseract_xxhash)
target_include_directories(tesseract_xxhash SYSTEM INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/..")
