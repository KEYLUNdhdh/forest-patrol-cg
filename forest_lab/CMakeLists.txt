add_library(forest_motion STATIC motion.cpp controllers.cpp world.cpp collision.cpp navigator.cpp)
target_compile_options(forest_motion PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
add_executable(forest_lab main.cpp render.cpp forest.cpp buildings.cpp ground_atlas.cpp robot.cpp composition.cpp tree_fade.cpp)
target_compile_features(forest_lab PRIVATE cxx_std_17)
target_compile_definitions(forest_lab PRIVATE GLFW_INCLUDE_NONE NOMINMAX)
target_link_libraries(forest_lab PRIVATE forest_motion glad glfw opengl32 gdi32)
target_compile_options(forest_lab PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
add_custom_target(forest_assets
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:forest_lab>/assets"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/assets/robot.obj"
        "${CMAKE_CURRENT_SOURCE_DIR}/assets/robot.mtl"
        "$<TARGET_FILE_DIR:forest_lab>/assets"
    VERBATIM)
add_dependencies(forest_lab forest_assets)

if(BUILD_TESTING)
    add_executable(forest_chase_trials chase_trials.cpp)
    target_link_libraries(forest_chase_trials PRIVATE forest_motion)
    add_test(NAME forest_free_chase COMMAND forest_chase_trials)
    add_executable(forest_terrain_tests terrain_tests.cpp forest.cpp buildings.cpp ground_atlas.cpp)
    target_link_libraries(forest_terrain_tests PRIVATE forest_motion)
    add_test(NAME forest_terrain COMMAND forest_terrain_tests)
    add_executable(forest_world_tests world_tests.cpp)
    target_link_libraries(forest_world_tests PRIVATE forest_motion)
    add_test(NAME forest_world COMMAND forest_world_tests)
    add_executable(forest_fade_render_tests fade_render_tests.cpp render.cpp)
    target_compile_definitions(forest_fade_render_tests PRIVATE NOMINMAX)
    target_compile_options(forest_fade_render_tests PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
    target_link_libraries(forest_fade_render_tests PRIVATE glad glfw opengl32 gdi32)
    add_test(NAME forest_fade_render COMMAND forest_fade_render_tests)
    add_executable(forest_composition_tests composition_tests.cpp composition.cpp forest.cpp buildings.cpp tree_fade.cpp)
    target_link_libraries(forest_composition_tests PRIVATE forest_motion)
    add_test(NAME forest_composition COMMAND forest_composition_tests)
    add_executable(forest_motion_tests motion_tests.cpp)
    target_link_libraries(forest_motion_tests PRIVATE forest_motion)
    add_test(NAME forest_motion COMMAND forest_motion_tests)
    add_executable(forest_paths_speed_tests paths_speed_tests.cpp)
    target_link_libraries(forest_paths_speed_tests PRIVATE forest_motion)
    add_test(NAME forest_paths_speed COMMAND forest_paths_speed_tests)
    add_test(NAME forest_render COMMAND forest_lab --obj --mode chase --seconds 6
        --view top --path --size 640x480 --capture "${CMAKE_CURRENT_BINARY_DIR}/render_check.ppm")
endif()

# Portable Windows classroom bundle, independent of the caller's working directory.
install(TARGETS forest_lab RUNTIME DESTINATION . COMPONENT Countryside)
install(FILES assets/robot.obj assets/robot.mtl DESTINATION assets COMPONENT Countryside)
install(FILES README.md Farm-Patrol.cmd DESTINATION . COMPONENT Countryside)
install(FILES docs/countryside-v1.jpg docs/dual-paths.jpg docs/chase-navigation.jpg DESTINATION docs COMPONENT Countryside)
if(MSVC)
    set(CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS_SKIP TRUE)
    include(InstallRequiredSystemLibraries)
    install(FILES ${CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS} DESTINATION . COMPONENT Countryside)
endif()
