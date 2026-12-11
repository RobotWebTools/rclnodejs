# Install rules added by rclnodejs create-package
install(FILES
  package.json
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  src
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  config
  dist
  launch
  node_modules
  DESTINATION share/${PROJECT_NAME}/
  OPTIONAL
)
