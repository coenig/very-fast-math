

CMAKE_MINIMUM_REQUIRED(VERSION 3.11.0)


find_package(GTest REQUIRED)

add_executable(runTests our_sample_test.cpp)
target_link_libraries(runTests PRIVATE VFM_MAIN_LIB GTest::gtest)

if(MSVC)
    target_link_options(runTests PRIVATE "/STACK:100000000")
endif()

add_test(NAME FormulaJit COMMAND runTests --gtest_filter=FormulaJit.*)

if(LEGACY_TESTS_ENABLED)
    add_test(NAME LegacyIntegrationTests COMMAND runTests --gtest_filter=IntegrationTests.*)
endif()

if(NOT WIN32)
    # The remaining suites assume Unix paths and tools.
    add_test(NAME OurUnitTests COMMAND runTests --gtest_filter=-FormulaJit.*:IntegrationTests.*)
endif()




# project(vfmGtests)

# cmake_minimum_required(VERSION 2.6)

# get_filename_component(PARENT_DIR ../ ABSOLUTE)
# include_directories(${PARENT_DIR}/src)
# include_directories(${PARENT_DIR}/include)

# # Locate GTest
# find_package(GTest REQUIRED)
# include_directories(${GTEST_INCLUDE_DIRS})

# # Link runTests with what we want to test and the GTest and pthread library
# add_executable(runTests our_sample_test.cpp)
# target_link_libraries(runTests ${GTEST_LIBRARIES} pthread)

