# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20)
project(omnignc LANGUAGES C CXX)

option(OMNIGNC_COVERAGE "Enable ASan, UBSan, and gcov coverage instrumentation" OFF)
option(OMNIGNC_TSAN "Build ThreadSanitizer concurrency test suite" OFF)
option(OMNIGNC_BUILD_TESTS "Build host unit and safety invariant tests" ON)
set(OMNIGNC_ETL_INCLUDE_DIR "" CACHE PATH "Optional path to local ETL include directory")
set(OMNIGNC_DOCTEST_INCLUDE_DIR "" CACHE PATH "Optional path to local doctest include directory")

include(FetchContent)

if(OMNIGNC_ETL_INCLUDE_DIR AND EXISTS "${OMNIGNC_ETL_INCLUDE_DIR}/etl/version.h")
  set(ETL_INC "${OMNIGNC_ETL_INCLUDE_DIR}")
elseif(DEFINED ENV{ETL_INCLUDE_DIR} AND EXISTS "$ENV{ETL_INCLUDE_DIR}/etl/version.h")
  set(ETL_INC "$ENV{ETL_INCLUDE_DIR}")
else()
  FetchContent_Declare(
    etl
    GIT_REPOSITORY https://github.com/ETLCPP/etl.git
    GIT_TAG 20.49.0
    GIT_SHALLOW TRUE
  )
  FetchContent_MakeAvailable(etl)
  set(ETL_INC "${etl_SOURCE_DIR}/include")
endif()

set(OMNIGNC_CORE_WARN_FLAGS
  -std=gnu++23
  -fno-exceptions
  -fno-rtti
  -fno-threadsafe-statics
  -Wcast-align
  -Wvla
  -Wall
  -Wextra
  -Werror
  -Werror=return-type
  -Werror=bidi-chars
  -fno-tree-loop-distribute-patterns
)

add_library(omnignc_core STATIC
  core/tracer.cpp
  core/ahrs.cpp
  core/pid.cpp
)
target_include_directories(omnignc_core PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${CMAKE_CURRENT_SOURCE_DIR}"
  "${ETL_INC}"
)
target_compile_options(omnignc_core PRIVATE ${OMNIGNC_CORE_WARN_FLAGS})

if(OMNIGNC_COVERAGE)
  target_compile_options(omnignc_core PRIVATE -O0 -g --coverage -fprofile-update=atomic -fsanitize=address,undefined)
endif()
if(OMNIGNC_TSAN)
  target_compile_options(omnignc_core PRIVATE -O1 -g -fsanitize=thread)
endif()

if(OMNIGNC_BUILD_TESTS)
  enable_testing()
  find_package(Threads REQUIRED)

  if(OMNIGNC_DOCTEST_INCLUDE_DIR AND EXISTS "${OMNIGNC_DOCTEST_INCLUDE_DIR}/doctest/doctest.h")
    set(DOCTEST_INC "${OMNIGNC_DOCTEST_INCLUDE_DIR}")
  else()
    FetchContent_Declare(
      doctest
      GIT_REPOSITORY https://github.com/doctest/doctest.git
      GIT_TAG v2.4.11
      GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(doctest)
    set(DOCTEST_INC "${doctest_SOURCE_DIR}")
  endif()

  if(OMNIGNC_TSAN)
    add_executable(omnignc_tsan_tests
      test/unit/test_seqlock_tsan.cpp
    )
    target_include_directories(omnignc_tsan_tests PRIVATE
      "${CMAKE_CURRENT_SOURCE_DIR}/include"
      "${CMAKE_CURRENT_SOURCE_DIR}"
      "${ETL_INC}"
      "${DOCTEST_INC}"
    )
    target_compile_definitions(omnignc_tsan_tests PRIVATE
      ETL_FORCE_STD_INITIALIZER_LIST
      OMNIGNC_TSAN_STANDALONE=1
    )
    target_compile_options(omnignc_tsan_tests PRIVATE
      -std=gnu++23
      -O1
      -g
      -fsanitize=thread
      -Wall
      -Wextra
      -Werror
      -Werror=return-type
      -Werror=bidi-chars
    )
    target_link_options(omnignc_tsan_tests PRIVATE -fsanitize=thread)
    target_link_libraries(omnignc_tsan_tests PRIVATE Threads::Threads)
    add_test(NAME omnignc_tsan_tests COMMAND omnignc_tsan_tests)
  else()
    add_executable(omnignc_tests
      hal/native/hal_native.cpp
      test/unit/test_primitives.cpp
      test/unit/test_seqlock_tsan.cpp
      test/unit/test_filter.cpp
      test/unit/test_pid.cpp
      test/integration/test_ahrs_backend_parity.cpp
      test/safety_invariants/test_boot_disarm.cpp
      test/safety_invariants/test_ahrs_gimbal_lock.cpp
      test/safety_invariants/test_ahrs_centrifugal.cpp
    )
    target_include_directories(omnignc_tests PRIVATE
      "${CMAKE_CURRENT_SOURCE_DIR}/include"
      "${CMAKE_CURRENT_SOURCE_DIR}"
      "${ETL_INC}"
      "${DOCTEST_INC}"
    )
    target_compile_options(omnignc_tests PRIVATE
      -std=gnu++23
      -Wall
      -Wextra
      -Werror
      -Werror=return-type
      -Werror=bidi-chars
    )
    target_compile_definitions(omnignc_tests PRIVATE ETL_FORCE_STD_INITIALIZER_LIST)
    if(OMNIGNC_COVERAGE)
      target_compile_options(omnignc_tests PRIVATE -O0 -g --coverage -fprofile-update=atomic -fsanitize=address,undefined)
      target_link_options(omnignc_tests PRIVATE --coverage -fsanitize=address,undefined)
    endif()
    target_link_libraries(omnignc_tests PRIVATE omnignc_core Threads::Threads)

    add_test(NAME omnignc_tests COMMAND omnignc_tests)
  endif()
endif()
