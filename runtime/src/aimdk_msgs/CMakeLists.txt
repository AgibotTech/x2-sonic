cmake_minimum_required(VERSION 3.16)
project(aimdk_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

# Humble's rosidl_adapter can split UTF-8 build paths when reading its IDL list.
if(CMAKE_CURRENT_BINARY_DIR MATCHES "[^ -~]" AND DEFINED rosidl_adapter_DIR)
  set(adapter_cmake "${rosidl_adapter_DIR}/rosidl_adapt_interfaces.cmake")
  if(EXISTS "${adapter_cmake}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${adapter_cmake}")
    file(READ "${adapter_cmake}" adapter_source)
    string(REPLACE
      [=[file(STRINGS "${idl_output}" idl_tuples)]=]
      [=[file(STRINGS "${idl_output}" idl_tuples ENCODING UTF-8)]=]
      adapter_utf8 "${adapter_source}")
    if(NOT "${adapter_source}" STREQUAL "${adapter_utf8}")
      set(adapter_override "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapt_interfaces_utf8.cmake")
      file(WRITE "${adapter_override}" "${adapter_utf8}")
      include("${adapter_override}")
    endif()
  endif()
endif()

file(GLOB interface_files CONFIGURE_DEPENDS RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}"
     "msg/*.msg" "srv/*.srv")
list(SORT interface_files)
rosidl_generate_interfaces(${PROJECT_NAME} ${interface_files}
                          DEPENDENCIES builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime builtin_interfaces)
get_filename_component(source_directory "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
install(FILES "${source_directory}/../../AIMDK_MSGS.lock.json"
        DESTINATION share/${PROJECT_NAME})
ament_package()
