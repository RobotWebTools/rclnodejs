# Build and install rules added by rclnodejs create-package
if(WIN32)
  find_program(NPM_EXECUTABLE NAMES npm.cmd npm REQUIRED)
else()
  find_program(NPM_EXECUTABLE NAMES npm REQUIRED)
endif()

add_custom_target(${PROJECT_NAME}_ts_build ALL
  COMMAND ${NPM_EXECUTABLE} run build
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "Building TypeScript sources for ${PROJECT_NAME}"
)

install(FILES
  package.json
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  dist
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  config
  launch
  node_modules
  DESTINATION share/${PROJECT_NAME}/
  OPTIONAL
)
