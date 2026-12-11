# Install rules added by rclnodejs create-package
install(FILES
  package.json
  DESTINATION share/${PROJECT_NAME}/
)

# Copy JavaScript sources into share/${PROJECT_NAME}/dist
install(DIRECTORY
  src/
  DESTINATION share/${PROJECT_NAME}/dist
  OPTIONAL
)

install(DIRECTORY
  config
  dist
  launch
  node_modules
  DESTINATION share/${PROJECT_NAME}/
  OPTIONAL
)
