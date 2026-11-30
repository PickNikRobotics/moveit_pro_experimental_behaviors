find_package(ament_cmake_gtest REQUIRED)

ament_add_gtest(test_behavior_plugins test_behavior_plugins.cpp)
target_link_libraries(test_behavior_plugins ${PROJECT_NAME})

ament_add_gtest(test_behavior_index test_behavior_index.cpp)
target_link_libraries(test_behavior_index ${PROJECT_NAME})
target_compile_definitions(
  test_behavior_index PRIVATE
  BEHAVIOR_INDEX_DATA_FILE="${PROJECT_SOURCE_DIR}/docs/behavior_index/behavior_index_data.js")

ament_add_gtest(test_json_utils test_json_utils.cpp)
target_link_libraries(test_json_utils ${PROJECT_NAME})

ament_add_gtest(test_json_editing test_json_editing.cpp)
target_link_libraries(test_json_editing ${PROJECT_NAME})
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  target_link_libraries(test_json_editing yaml-cpp::yaml-cpp)
else()
  target_link_libraries(test_json_editing yaml-cpp)
endif()

ament_add_gtest(test_json_transport test_json_transport.cpp TIMEOUT 120)
target_link_libraries(test_json_transport ${PROJECT_NAME})
