# Lunar lander problem, as the library app_lunar_lander.
# Requires Box2D 2.4 (the C++ API, not Box2D 3): see install_box2d.sh.
find_package(box2d CONFIG QUIET)
if(NOT TARGET box2d::box2d)
	message(FATAL_ERROR "Box2D 2.4 not found: run lunar-lander/install_box2d.sh (then, for a custom prefix, configure with "
						"-DCMAKE_PREFIX_PATH=<prefix>), or set APP_LUNAR_LANDER to OFF.")
endif()

add_library(app_lunar_lander STATIC
	src/lunarWorld.cpp src/lunarWorld.h
	src/lunarLander.cpp src/lunarLander.h)
target_include_directories(app_lunar_lander PUBLIC src)
target_link_libraries(app_lunar_lander PUBLIC GEGELATI::GEGELATI box2d::box2d)
