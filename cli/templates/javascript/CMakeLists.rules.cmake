# Install rules added by rclnodejs create-package
install(FILES
  package.json
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  src
  node_modules
  DESTINATION share/${PROJECT_NAME}/
  ${node_install_permissions}
)

install(DIRECTORY
  config
  dist
  launch
  DESTINATION share/${PROJECT_NAME}/
  OPTIONAL
)
