add_executable(MfaSplitTests "${CMAKE_CURRENT_SOURCE_DIR}/JointsTest.cpp")
target_link_libraries(MfaSplitTests PRIVATE MfaSplit)
foreach(case off gap pegs curved locked stuck details fittest guide small sideup bed printer)
    add_test(NAME joints_${case} COMMAND MfaSplitTests ${case})
endforeach()

add_executable(MfaPaintTests "${CMAKE_CURRENT_SOURCE_DIR}/PaintTest.cpp")
target_link_libraries(MfaPaintTests PRIVATE MfaSplit)
add_test(NAME paint_colors COMMAND MfaPaintTests)
# The test writes its 3MF files with the libzip that MfaSplit uses.
target_include_directories(MfaPaintTests PRIVATE "$<TARGET_PROPERTY:MfaSplit,INCLUDE_DIRECTORIES>")
target_compile_definitions(MfaPaintTests PRIVATE "$<TARGET_PROPERTY:MfaSplit,COMPILE_DEFINITIONS>")
