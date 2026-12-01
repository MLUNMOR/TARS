cmake_minimum_required(VERSION 3.8)
project(leader)

# Dependencias necesarias para el paquete actual
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(xacro REQUIRED)

# Genera el URDF desde el xacro al compilar
xacro_add_files(
  urdf/ugv.urdf.xacro
  INSTALL DESTINATION urdf
)

# Instala las carpetas de recursos del paquete
install(
  DIRECTORY urdf launch config rviz meshes materials worlds
  DESTINATION share/${PROJECT_NAME}
)

# Instala el script Python como ejecutable (sin extensión .py)
install(
  PROGRAMS leader/teleop_keyboard.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME teleop_keyboard
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()