find_package(benchmark REQUIRED)
find_package(Threads REQUIRED)

add_executable(tesseract_state_solver_kdl_jacobian_benchmarks kdl_jacobian_benchmarks.cpp)
target_link_libraries(
  tesseract_state_solver_kdl_jacobian_benchmarks
  PRIVATE benchmark::benchmark
          tesseract::state_solver_kdl
          tesseract::urdf
          Threads::Threads)
target_compile_options(tesseract_state_solver_kdl_jacobian_benchmarks PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                                              ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_state_solver_kdl_jacobian_benchmarks
                           PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_cxx_version(tesseract_state_solver_kdl_jacobian_benchmarks PUBLIC VERSION ${TESSERACT_CXX_VERSION})
add_dependencies(tesseract_state_solver_kdl_jacobian_benchmarks tesseract::state_solver_kdl)
target_clang_tidy(tesseract_state_solver_kdl_jacobian_benchmarks ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
