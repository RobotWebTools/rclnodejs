if(NOT IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/node_modules")
  message(FATAL_ERROR
    "Missing node_modules in ${CMAKE_CURRENT_SOURCE_DIR}. "
    "Run \"npm install\" before \"colcon build\"."
  )
endif()

if(BUILD_TESTING AND ament_lint_common_FOUND)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_cppcheck ament_cmake_uncrustify
    ament_cmake_flake8 ament_cmake_pep257
    ament_cmake_lint_cmake ament_cmake_xmllint
  )
  ament_flake8(launch)
  ament_pep257(launch)
  ament_lint_cmake(CMakeLists.txt)
  ament_xmllint(package.xml)
endif()

if(NOT AMENT_CMAKE_SYMLINK_INSTALL)
  set(node_install_permissions USE_SOURCE_PERMISSIONS)
endif()