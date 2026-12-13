cmake_minimum_required(VERSION 3.16)
project(ur_description)

find_package(ament_cmake REQUIRED)

# Minimal vendored subset: only the genuine UR10e visual meshes used by the
# Bad Apple drawing demo.  See SOURCE.md for the exact upstream revision.
install(
  DIRECTORY meshes
  DESTINATION share/${PROJECT_NAME}
)
install(
  FILES LICENSE README.md SOURCE.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
