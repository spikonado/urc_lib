set(srcs
  protocol.c
  urc.c
  urc_motor.c
)

set(include_dirs
  include/
)

set(priv_include_dirs
  src/
)

message(STATUS "DEBUG: Using urc_lib component directory: ${CMAKE_CURRENT_LIST_DIR}.")

set(requires
)

set(priv_requires
  driver
  esp_timer
)

if(COMMAND add_prefix)
  add_prefix(srcs "${CMAKE_CURRENT_LIST_DIR}/src/" ${srcs})
  add_prefix(include_dirs "${CMAKE_CURRENT_LIST_DIR}/" ${include_dirs})
  add_prefix(priv_include_dirs "${CMAKE_CURRENT_LIST_DIR}/" ${priv_include_dirs})
else()
  list(TRANSFORM srcs PREPEND "src/")
endif()

idf_component_register(
  SRCS ${srcs}
  INCLUDE_DIRS ${include_dirs}
  PRIV_INCLUDE_DIRS ${priv_include_dirs}
  REQUIRES ${requires}
  PRIV_REQUIRES ${priv_requires}
)
