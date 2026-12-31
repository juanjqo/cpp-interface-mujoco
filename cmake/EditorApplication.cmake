# Makes mujoco_stage_editor an application of the desktop, besides a command: it is in the menu of applications, with its icon, and
# opens files from the file manager. CMakeLists.txt includes it, after the target of the editor.

if(APPLE)
    # An app, with the same program as the command. It uses the installed library, so it needs it: it is not for other computers
    enable_language(OBJCXX)
    add_executable(mujoco_stage_editor_app MACOSX_BUNDLE
        apps/mujoco_stage_editor.cpp
        apps/macos/opened_files.mm
        apps/macos/mujoco_stage.icns)
    set_source_files_properties(apps/macos/mujoco_stage.icns PROPERTIES MACOSX_PACKAGE_LOCATION Resources)
    get_target_property(EDITOR_LIBRARIES mujoco_stage_editor LINK_LIBRARIES)
    get_target_property(EDITOR_DEFINITIONS mujoco_stage_editor COMPILE_DEFINITIONS)
    target_link_libraries(mujoco_stage_editor_app PRIVATE ${EDITOR_LIBRARIES} "-framework Cocoa")
    if(EDITOR_DEFINITIONS)
        target_compile_definitions(mujoco_stage_editor_app PRIVATE ${EDITOR_DEFINITIONS})
    endif()
    target_compile_definitions(mujoco_stage_editor_app PRIVATE IS_MACOS_APP)
    set_target_properties(mujoco_stage_editor_app PROPERTIES
        OUTPUT_NAME mujoco_stage_editor
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/app.noindex  # Spotlight ignores .noindex: it only shows the installed app
        MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
        MACOSX_BUNDLE_INFO_PLIST ${CMAKE_CURRENT_SOURCE_DIR}/apps/macos/Info.plist.in
        OBJCXX_STANDARD 20
        INSTALL_RPATH_USE_LINK_PATH ON)

    # Where macOS looks for apps: that of all the users, or that of this one if the library is not installed for all of them
    if(CMAKE_INSTALL_PREFIX MATCHES "^(/usr/local|/opt/homebrew)/?$")
        set(DEFAULT_APPLICATIONS_DIR /Applications)
    else()
        set(DEFAULT_APPLICATIONS_DIR "$ENV{HOME}/Applications")
    endif()
    set(MUJOCO_STAGE_APPLICATIONS_DIR ${DEFAULT_APPLICATIONS_DIR} CACHE PATH "Folder of the app of the editor (macOS)")
    install(TARGETS mujoco_stage_editor_app BUNDLE DESTINATION ${MUJOCO_STAGE_APPLICATIONS_DIR})
    # The folder of the library is known when it is installed: cmake --install has --prefix. Changing the program breaks its
    # signature, so the app is signed again, without a certificate: Apple silicon does not run programs without a signature
    install(CODE "
        set(LIBDIR \"${CMAKE_INSTALL_LIBDIR}\")
        if(NOT IS_ABSOLUTE \"\${LIBDIR}\")
            get_filename_component(LIBDIR \"\${CMAKE_INSTALL_PREFIX}/\${LIBDIR}\" ABSOLUTE)
        endif()
        set(APP \"\$ENV{DESTDIR}${MUJOCO_STAGE_APPLICATIONS_DIR}/mujoco_stage_editor.app\")
        set(PROGRAM \"\${APP}/Contents/MacOS/mujoco_stage_editor\")
        # It cannot be added twice, and it is there already if another library is in the same folder
        execute_process(COMMAND install_name_tool -delete_rpath \"\${LIBDIR}\" \"\${PROGRAM}\" OUTPUT_QUIET ERROR_QUIET)
        foreach(command \"install_name_tool;-add_rpath;\${LIBDIR};\${PROGRAM}\"
                        \"codesign;--force;--sign;-;\${APP}\")
            execute_process(COMMAND \${command} RESULT_VARIABLE result ERROR_VARIABLE error)
            if(NOT result EQUAL 0)
                message(WARNING \"The app of the editor may not start: \${error}\")
            endif()
        endforeach()
        # When an app is replaced, only the dates of what is inside change, and macOS would still show the old icon
        file(TOUCH_NOCREATE \"\${APP}\")")
elseif(UNIX)
    install(FILES apps/linux/mujoco_stage_editor.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/mime/packages)
    # With the path of the program, since it is not always in the PATH of the desktop. It is known when it is installed: cmake
    # --install has --prefix. Then the desktop is told that there are new files, as the packages of Debian do on their own
    install(CODE "
        set(BINDIR \"${CMAKE_INSTALL_BINDIR}\")
        set(DATADIR \"${CMAKE_INSTALL_DATADIR}\")
        foreach(folder BINDIR DATADIR)
            if(NOT IS_ABSOLUTE \"\${\${folder}}\")
                set(\${folder} \"\${CMAKE_INSTALL_PREFIX}/\${\${folder}}\")
            endif()
        endforeach()
        set(EDITOR \"\${BINDIR}/mujoco_stage_editor\")
        configure_file(\"${CMAKE_CURRENT_SOURCE_DIR}/apps/linux/mujoco_stage_editor.desktop.in\"
            \"${CMAKE_CURRENT_BINARY_DIR}/mujoco_stage_editor.desktop\" @ONLY)
        file(INSTALL \"${CMAKE_CURRENT_BINARY_DIR}/mujoco_stage_editor.desktop\" DESTINATION \"\${DATADIR}/applications\")
        if(\"\$ENV{DESTDIR}\" STREQUAL \"\")
            # GNOME only reads the icons again if the date of this folder changes, which does not when an icon is replaced
            file(TOUCH_NOCREATE \"\${DATADIR}/icons/hicolor\")
            foreach(command \"update-mime-database;\${DATADIR}/mime\" \"update-desktop-database;\${DATADIR}/applications\")
                execute_process(COMMAND \${command} OUTPUT_QUIET ERROR_QUIET RESULT_VARIABLE ignored)
            endforeach()
        endif()")
endif()
