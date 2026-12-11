# Legacy YAPS v0.2 SOP (2014-2020), built only to run the old scenes and compare.
yaps_add_plugin(SOP_YAPS
    SOURCES SOP_YAPS.cpp YAPS_Field.cpp YAPS_Util.cpp
)

# Old code: start without IGNORE_HDK_DEPRECATIONS to see what's deprecated.
# target_compile_definitions(SOP_YAPS PRIVATE IGNORE_HDK_DEPRECATIONS)

# Unit-test HDA, node help and the OnLoaded script, where HOUDINI_PATH finds them.
install(DIRECTORY houdini/otls houdini/help houdini/scripts
        DESTINATION houdini)
