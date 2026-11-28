add_library(forest_motion STATIC motion.cpp controllers.cpp world.cpp collision.cpp navigator.cpp)
target_compile_options(forest_motion PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
add_executable(forest_lab main.cpp render.cpp forest.cpp buildings.cpp ground_atlas.cpp robot.cpp composition.cpp tree_fade.cpp)
# Keep one runnable application directory, including with multi-config generators.
set(forest_runtime_dir "${PROJECT_SOURCE_DIR}/run/ForestPatrol")
set_target_properties(forest_lab PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${forest_runtime_dir}")
foreach(config DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
    set_target_properties(forest_lab PROPERTIES "RUNTIME_OUTPUT_DIRECTORY_${config}" "${forest_runtime_dir}")
endforeach()

target_compile_features(forest_lab PRIVATE cxx_std_17)
target_compile_definitions(forest_lab PRIVATE GLFW_INCLUDE_NONE NOMINMAX)
target_link_libraries(forest_lab PRIVATE forest_motion glad glfw opengl32 gdi32)
target_compile_options(forest_lab PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
add_custom_target(forest_assets
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:forest_lab>/assets" "$<TARGET_FILE_DIR:forest_lab>/docs"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/assets/robot.obj"
        "${CMAKE_CURRENT_SOURCE_DIR}/assets/robot.mtl"
        "${CMAKE_CURRENT_SOURCE_DIR}/assets/batman.obj"
        "${CMAKE_CURRENT_SOURCE_DIR}/assets/batman.mtl"
        "${CMAKE_CURRENT_SOURCE_DIR}/assets/batman.rig"
        "${CMAKE_CURRENT_SOURCE_DIR}/assets/batman-source.txt"
        "$<TARGET_FILE_DIR:forest_lab>/assets"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/README.md"
        "${CMAKE_CURRENT_SOURCE_DIR}/Farm-Patrol.cmd"
        "${CMAKE_CURRENT_SOURCE_DIR}/Batman-Patrol.cmd"
        "${CMAKE_CURRENT_SOURCE_DIR}/Batman-Chase.cmd"
        "${CMAKE_CURRENT_SOURCE_DIR}/Presentation-Guide.cmd"
        "$<TARGET_FILE_DIR:forest_lab>"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/docs/countryside-v1.jpg"
        "${CMAKE_CURRENT_SOURCE_DIR}/docs/dual-paths.jpg"
        "${CMAKE_CURRENT_SOURCE_DIR}/docs/chase-navigation.jpg"
        "${CMAKE_CURRENT_SOURCE_DIR}/docs/batman.jpg"
        "${CMAKE_CURRENT_SOURCE_DIR}/docs/batman-performance.json"
        "$<TARGET_FILE_DIR:forest_lab>/docs"
    VERBATIM)
add_dependencies(forest_lab forest_assets)
add_executable(forest_rabbit_orbit_tests rabbit_orbit_tests.cpp)
target_link_libraries(forest_rabbit_orbit_tests PRIVATE forest_motion)
add_test(NAME forest_rabbit_orbit COMMAND forest_rabbit_orbit_tests)
add_executable(forest_bcrw_tests bcrw_tests.cpp)
target_link_libraries(forest_bcrw_tests PRIVATE forest_motion)
add_test(NAME forest_bcrw COMMAND forest_bcrw_tests)

if(BUILD_TESTING)
    add_test(NAME forest_showcase COMMAND forest_lab --showcase-audit --size 640x360 --rabbit-seed 2026)
    add_executable(forest_prediction_line_tests prediction_line_tests.cpp)
    add_test(NAME forest_prediction_line COMMAND forest_prediction_line_tests)
    add_executable(forest_model_tests model_tests.cpp robot.cpp)
    target_compile_options(forest_model_tests PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
    add_test(NAME forest_models COMMAND forest_model_tests "${CMAKE_CURRENT_SOURCE_DIR}/assets")
    add_test(NAME forest_batman_render COMMAND forest_lab --model batman --mode patrol --seconds 2
        --view front --arm --size 640x480 --rabbit-seed 2026
        --capture "${CMAKE_CURRENT_BINARY_DIR}/batman_check.ppm")
    add_executable(forest_prediction_tests prediction_tests.cpp)
    target_link_libraries(forest_prediction_tests PRIVATE forest_motion)
    add_test(NAME forest_prediction COMMAND forest_prediction_tests)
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
install(FILES assets/robot.obj assets/robot.mtl assets/batman.obj assets/batman.mtl assets/batman.rig
    assets/batman-source.txt DESTINATION assets COMPONENT Countryside)
install(FILES README.md Farm-Patrol.cmd Batman-Patrol.cmd Batman-Chase.cmd Presentation-Guide.cmd DESTINATION . COMPONENT Countryside)
install(FILES docs/countryside-v1.jpg docs/dual-paths.jpg docs/chase-navigation.jpg docs/batman.jpg docs/batman-performance.json
    DESTINATION docs COMPONENT Countryside)
if(MSVC)
    set(CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS_SKIP TRUE)
    include(InstallRequiredSystemLibraries)
    if(CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS)
        add_custom_command(TARGET forest_assets POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different ${CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS} "$<TARGET_FILE_DIR:forest_lab>"
            VERBATIM)
    endif()
    install(FILES ${CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS} DESTINATION . COMPONENT Countryside)
endif()
