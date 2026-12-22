#!/usr/bin/env python3
"""
Generates a valid, complete two-target Xcode project (RoomScanRecorder.xcodeproj/project.pbxproj)
with RoomScanRecorderCore (framework target) and RoomScanRecorder (application target linking and embedding Core).
Includes PBXCopyFilesBuildPhase (Embed Frameworks) with CodeSignOnCopy for dynamic framework packaging.
"""
import os
import uuid

def gen_id():
    return uuid.uuid4().hex[:24].upper()

def generate_pbxproj():
    core_files = [
        "TransformUtils.swift",
        "IntrinsicsUtils.swift",
        "DepthEncoder.swift",
        "ImageEncoder.swift",
        "SyncTracker.swift",
        "ScanPackageExporter.swift",
        "PixelBufferUtils.swift",
        "CaptureSessionManager.swift",
        "VideoRecorder.swift",
        "CaptureSessionCoordinator.swift"
    ]
    app_files = [
        "ARRecorderSession.swift",
        "ContentView.swift",
        "RoomScanRecorderApp.swift"
    ]
    
    file_refs = {}
    build_files_core = {}
    build_files_app = {}

    for f in core_files:
        file_refs[f] = gen_id()
        build_files_core[f] = gen_id()

    for f in app_files:
        file_refs[f] = gen_id()
        build_files_app[f] = gen_id()

    plist_ref = gen_id()
    app_prod_ref = gen_id()
    core_prod_ref = gen_id()
    core_link_build_file = gen_id()
    core_embed_build_file = gen_id()
    
    group_main = gen_id()
    group_core = gen_id()
    group_app = gen_id()
    group_products = gen_id()
    group_frameworks = gen_id()

    target_core = gen_id()
    target_app = gen_id()
    
    phase_core_sources = gen_id()
    phase_core_frameworks = gen_id()

    phase_app_sources = gen_id()
    phase_app_frameworks = gen_id()
    phase_app_resources = gen_id()
    phase_app_embed = gen_id()

    target_dep_core = gen_id()
    container_item_proxy_core = gen_id()

    project_id = gen_id()
    config_list_proj = gen_id()
    config_list_target_core = gen_id()
    config_list_target_app = gen_id()

    config_proj_debug = gen_id()
    config_proj_release = gen_id()
    config_core_debug = gen_id()
    config_core_release = gen_id()
    config_app_debug = gen_id()
    config_app_release = gen_id()

    out = []
    out.append('/* !$*UTF8*$! */')
    out.append('{')
    out.append('\tarchiveVersion = 1;')
    out.append('\tclasses = {')
    out.append('\t};')
    out.append('\tobjectVersion = 56;')
    out.append('\tobjects = {')

    # PBXBuildFile
    out.append('\n/* Begin PBXBuildFile section */')
    for f in core_files:
        out.append(f'\t\t{build_files_core[f]} /* {f} in Sources */ = {{isa = PBXBuildFile; fileRef = {file_refs[f]} /* {f} */; }};')
    for f in app_files:
        out.append(f'\t\t{build_files_app[f]} /* {f} in Sources */ = {{isa = PBXBuildFile; fileRef = {file_refs[f]} /* {f} */; }};')
    out.append(f'\t\t{core_link_build_file} /* RoomScanRecorderCore.framework in Frameworks */ = {{isa = PBXBuildFile; fileRef = {core_prod_ref} /* RoomScanRecorderCore.framework */; }};')
    out.append(f'\t\t{core_embed_build_file} /* RoomScanRecorderCore.framework in Embed Frameworks */ = {{isa = PBXBuildFile; fileRef = {core_prod_ref} /* RoomScanRecorderCore.framework */; settings = {{ATTRIBUTES = (CodeSignOnCopy, RemoveHeadersOnCopy, ); }}; }};')
    out.append('/* End PBXBuildFile section */')

    # PBXContainerItemProxy
    out.append('\n/* Begin PBXContainerItemProxy section */')
    out.append(f'\t\t{container_item_proxy_core} /* PBXContainerItemProxy */ = {{')
    out.append('\t\t\tisa = PBXContainerItemProxy;')
    out.append(f'\t\t\tcontainerPortal = {project_id} /* Project object */;')
    out.append('\t\t\tproxyType = 1;')
    out.append(f'\t\t\tremoteGlobalIDString = {target_core};')
    out.append('\t\t\tremoteInfo = RoomScanRecorderCore;')
    out.append('\t\t};')
    out.append('/* End PBXContainerItemProxy section */')

    # PBXCopyFilesBuildPhase (Embed Frameworks)
    out.append('\n/* Begin PBXCopyFilesBuildPhase section */')
    out.append(f'\t\t{phase_app_embed} /* Embed Frameworks */ = {{')
    out.append('\t\t\tisa = PBXCopyFilesBuildPhase;')
    out.append('\t\t\tbuildActionMask = 2147483647;')
    out.append('\t\t\tdstPath = "";')
    out.append('\t\t\tdstSubfolderSpec = 10;')
    out.append('\t\t\tfiles = (')
    out.append(f'\t\t\t\t{core_embed_build_file} /* RoomScanRecorderCore.framework in Embed Frameworks */,')
    out.append('\t\t\t);')
    out.append('\t\t\tname = "Embed Frameworks";')
    out.append('\t\t\trunOnlyForDeploymentPostprocessing = 0;')
    out.append('\t\t};')
    out.append('/* End PBXCopyFilesBuildPhase section */')

    # PBXFileReference
    out.append('\n/* Begin PBXFileReference section */')
    out.append(f'\t\t{core_prod_ref} /* RoomScanRecorderCore.framework */ = {{isa = PBXFileReference; explicitFileType = wrapper.framework; includeInIndex = 0; path = RoomScanRecorderCore.framework; sourceTree = BUILT_PRODUCTS_DIR; }};')
    out.append(f'\t\t{app_prod_ref} /* RoomScanRecorder.app */ = {{isa = PBXFileReference; explicitFileType = wrapper.application; includeInIndex = 0; path = RoomScanRecorder.app; sourceTree = BUILT_PRODUCTS_DIR; }};')
    out.append(f'\t\t{plist_ref} /* Info.plist */ = {{isa = PBXFileReference; lastKnownFileType = text.plist.xml; path = Info.plist; sourceTree = "<group>"; }};')
    for f in core_files:
        out.append(f'\t\t{file_refs[f]} /* {f} */ = {{isa = PBXFileReference; lastKnownFileType = sourcecode.swift; path = {f}; sourceTree = "<group>"; }};')
    for f in app_files:
        out.append(f'\t\t{file_refs[f]} /* {f} */ = {{isa = PBXFileReference; lastKnownFileType = sourcecode.swift; path = {f}; sourceTree = "<group>"; }};')
    out.append('/* End PBXFileReference section */')

    # PBXFrameworksBuildPhase
    out.append('\n/* Begin PBXFrameworksBuildPhase section */')
    out.append(f'\t\t{phase_core_frameworks} /* Frameworks */ = {{')
    out.append('\t\t\tisa = PBXFrameworksBuildPhase;')
    out.append('\t\t\tbuildActionMask = 2147483647;')
    out.append('\t\t\tfiles = (')
    out.append('\t\t\t);')
    out.append('\t\t\trunOnlyForDeploymentPostprocessing = 0;')
    out.append('\t\t};')
    out.append(f'\t\t{phase_app_frameworks} /* Frameworks */ = {{')
    out.append('\t\t\tisa = PBXFrameworksBuildPhase;')
    out.append('\t\t\tbuildActionMask = 2147483647;')
    out.append('\t\t\tfiles = (')
    out.append(f'\t\t\t\t{core_link_build_file} /* RoomScanRecorderCore.framework in Frameworks */,')
    out.append('\t\t\t);')
    out.append('\t\t\trunOnlyForDeploymentPostprocessing = 0;')
    out.append('\t\t};')
    out.append('/* End PBXFrameworksBuildPhase section */')

    # PBXGroup
    out.append('\n/* Begin PBXGroup section */')
    out.append(f'\t\t{group_main} = {{')
    out.append('\t\t\tisa = PBXGroup;')
    out.append('\t\t\tchildren = (')
    out.append(f'\t\t\t\t{group_app} /* App */,')
    out.append(f'\t\t\t\t{group_core} /* Core */,')
    out.append(f'\t\t\t\t{plist_ref} /* Info.plist */,')
    out.append(f'\t\t\t\t{group_frameworks} /* Frameworks */,')
    out.append(f'\t\t\t\t{group_products} /* Products */,')
    out.append('\t\t\t);')
    out.append('\t\t\tsourceTree = "<group>";')
    out.append('\t\t};')

    out.append(f'\t\t{group_app} /* App */ = {{')
    out.append('\t\t\tisa = PBXGroup;')
    out.append('\t\t\tchildren = (')
    for f in app_files:
        out.append(f'\t\t\t\t{file_refs[f]} /* {f} */,')
    out.append('\t\t\t);')
    out.append('\t\t\tpath = Sources/RoomScanRecorderApp;')
    out.append('\t\t\tsourceTree = "<group>";')
    out.append('\t\t};')

    out.append(f'\t\t{group_core} /* Core */ = {{')
    out.append('\t\t\tisa = PBXGroup;')
    out.append('\t\t\tchildren = (')
    for f in core_files:
        out.append(f'\t\t\t\t{file_refs[f]} /* {f} */,')
    out.append('\t\t\t);')
    out.append('\t\t\tpath = Sources/RoomScanRecorderCore;')
    out.append('\t\t\tsourceTree = "<group>";')
    out.append('\t\t};')

    out.append(f'\t\t{group_frameworks} /* Frameworks */ = {{')
    out.append('\t\t\tisa = PBXGroup;')
    out.append('\t\t\tchildren = (')
    out.append('\t\t\t);')
    out.append('\t\t\tsourceTree = "<group>";')
    out.append('\t\t};')

    out.append(f'\t\t{group_products} /* Products */ = {{')
    out.append('\t\t\tisa = PBXGroup;')
    out.append('\t\t\tchildren = (')
    out.append(f'\t\t\t\t{core_prod_ref} /* RoomScanRecorderCore.framework */,')
    out.append(f'\t\t\t\t{app_prod_ref} /* RoomScanRecorder.app */,')
    out.append('\t\t\t);')
    out.append('\t\t\tsourceTree = "<group>";')
    out.append('\t\t};')
    out.append('/* End PBXGroup section */')

    # PBXNativeTarget: Core
    out.append('\n/* Begin PBXNativeTarget section */')
    out.append(f'\t\t{target_core} /* RoomScanRecorderCore */ = {{')
    out.append('\t\t\tisa = PBXNativeTarget;')
    out.append(f'\t\t\tbuildConfigurationList = {config_list_target_core} /* Build configuration list for PBXNativeTarget "RoomScanRecorderCore" */;')
    out.append('\t\t\tbuildPhases = (')
    out.append(f'\t\t\t\t{phase_core_sources} /* Sources */,')
    out.append(f'\t\t\t\t{phase_core_frameworks} /* Frameworks */,')
    out.append('\t\t\t);')
    out.append('\t\t\tbuildRules = (')
    out.append('\t\t\t);')
    out.append('\t\t\tdependencies = (')
    out.append('\t\t\t);')
    out.append('\t\t\tname = RoomScanRecorderCore;')
    out.append('\t\t\tproductName = RoomScanRecorderCore;')
    out.append(f'\t\t\tproductReference = {core_prod_ref} /* RoomScanRecorderCore.framework */;')
    out.append('\t\t\tproductType = "com.apple.product-type.framework";')
    out.append('\t\t};')

    # PBXNativeTarget: App
    out.append(f'\t\t{target_app} /* RoomScanRecorder */ = {{')
    out.append('\t\t\tisa = PBXNativeTarget;')
    out.append(f'\t\t\tbuildConfigurationList = {config_list_target_app} /* Build configuration list for PBXNativeTarget "RoomScanRecorder" */;')
    out.append('\t\t\tbuildPhases = (')
    out.append(f'\t\t\t\t{phase_app_sources} /* Sources */,')
    out.append(f'\t\t\t\t{phase_app_frameworks} /* Frameworks */,')
    out.append(f'\t\t\t\t{phase_app_resources} /* Resources */,')
    out.append(f'\t\t\t\t{phase_app_embed} /* Embed Frameworks */,')
    out.append('\t\t\t);')
    out.append('\t\t\tbuildRules = (')
    out.append('\t\t\t);')
    out.append('\t\t\tdependencies = (')
    out.append(f'\t\t\t\t{target_dep_core} /* PBXTargetDependency */,')
    out.append('\t\t\t);')
    out.append('\t\t\tname = RoomScanRecorder;')
    out.append('\t\t\tproductName = RoomScanRecorder;')
    out.append(f'\t\t\tproductReference = {app_prod_ref} /* RoomScanRecorder.app */;')
    out.append('\t\t\tproductType = "com.apple.product-type.application";')
    out.append('\t\t};')
    out.append('/* End PBXNativeTarget section */')

    # PBXProject
    out.append('\n/* Begin PBXProject section */')
    out.append(f'\t\t{project_id} /* Project object */ = {{')
    out.append('\t\t\tisa = PBXProject;')
    out.append('\t\t\tattributes = {')
    out.append('\t\t\t\tBuildIndependentTargetsInParallel = 1;')
    out.append('\t\t\t\tLastUpgradeCheck = 1500;')
    out.append('\t\t\t\tTargetAttributes = {')
    out.append(f'\t\t\t\t\t{target_core} = {{')
    out.append('\t\t\t\t\t\tCreatedOnToolsVersion = 15.0;')
    out.append('\t\t\t\t\t};')
    out.append(f'\t\t\t\t\t{target_app} = {{')
    out.append('\t\t\t\t\t\tCreatedOnToolsVersion = 15.0;')
    out.append('\t\t\t\t\t};')
    out.append('\t\t\t\t};')
    out.append('\t\t\t};')
    out.append(f'\t\t\tbuildConfigurationList = {config_list_proj} /* Build configuration list for PBXProject "RoomScanRecorder" */;')
    out.append('\t\t\tcompatibilityVersion = "Xcode 14.0";')
    out.append('\t\t\tdevelopmentRegion = en;')
    out.append('\t\t\thasScannedForEncodings = 0;')
    out.append('\t\t\tknownRegions = (')
    out.append('\t\t\t\ten,')
    out.append('\t\t\t\tBase,')
    out.append('\t\t\t);')
    out.append(f'\t\t\tmainGroup = {group_main};')
    out.append(f'\t\t\tproductRefGroup = {group_products} /* Products */;')
    out.append('\t\t\tprojectDirPath = "";')
    out.append('\t\t\tprojectRoot = "";')
    out.append('\t\t\ttargets = (')
    out.append(f'\t\t\t\t{target_core} /* RoomScanRecorderCore */,')
    out.append(f'\t\t\t\t{target_app} /* RoomScanRecorder */,')
    out.append('\t\t\t);')
    out.append('\t\t};')
    out.append('/* End PBXProject section */')

    # PBXResourcesBuildPhase
    out.append('\n/* Begin PBXResourcesBuildPhase section */')
    out.append(f'\t\t{phase_app_resources} /* Resources */ = {{')
    out.append('\t\t\tisa = PBXResourcesBuildPhase;')
    out.append('\t\t\tbuildActionMask = 2147483647;')
    out.append('\t\t\tfiles = (')
    out.append('\t\t\t);')
    out.append('\t\t\trunOnlyForDeploymentPostprocessing = 0;')
    out.append('\t\t};')
    out.append('/* End PBXResourcesBuildPhase section */')

    # PBXSourcesBuildPhase
    out.append('\n/* Begin PBXSourcesBuildPhase section */')
    out.append(f'\t\t{phase_core_sources} /* Sources */ = {{')
    out.append('\t\t\tisa = PBXSourcesBuildPhase;')
    out.append('\t\t\tbuildActionMask = 2147483647;')
    out.append('\t\t\tfiles = (')
    for f in core_files:
        out.append(f'\t\t\t\t{build_files_core[f]} /* {f} in Sources */,')
    out.append('\t\t\t);')
    out.append('\t\t\trunOnlyForDeploymentPostprocessing = 0;')
    out.append('\t\t};')

    out.append(f'\t\t{phase_app_sources} /* Sources */ = {{')
    out.append('\t\t\tisa = PBXSourcesBuildPhase;')
    out.append('\t\t\tbuildActionMask = 2147483647;')
    out.append('\t\t\tfiles = (')
    for f in app_files:
        out.append(f'\t\t\t\t{build_files_app[f]} /* {f} in Sources */,')
    out.append('\t\t\t);')
    out.append('\t\t\trunOnlyForDeploymentPostprocessing = 0;')
    out.append('\t\t};')
    out.append('/* End PBXSourcesBuildPhase section */')

    # PBXTargetDependency
    out.append('\n/* Begin PBXTargetDependency section */')
    out.append(f'\t\t{target_dep_core} /* PBXTargetDependency */ = {{')
    out.append('\t\t\tisa = PBXTargetDependency;')
    out.append(f'\t\t\ttarget = {target_core} /* RoomScanRecorderCore */;')
    out.append(f'\t\t\ttargetProxy = {container_item_proxy_core} /* PBXContainerItemProxy */;')
    out.append('\t\t};')
    out.append('/* End PBXTargetDependency section */')

    # XCBuildConfiguration
    out.append('\n/* Begin XCBuildConfiguration section */')
    out.append(f'\t\t{config_proj_debug} /* Debug */ = {{')
    out.append('\t\t\tisa = XCBuildConfiguration;')
    out.append('\t\t\tbuildSettings = {')
    out.append('\t\t\t\tALWAYS_SEARCH_USER_PATHS = NO;')
    out.append('\t\t\t\tCLANG_ENABLE_MODULES = YES;')
    out.append('\t\t\t\tCLANG_ENABLE_OBJC_ARC = YES;')
    out.append('\t\t\t\tCOPY_PHASE_STRIP = NO;')
    out.append('\t\t\t\tDEBUG_INFORMATION_FORMAT = dwarf;')
    out.append('\t\t\t\tENABLE_TESTABILITY = YES;')
    out.append('\t\t\t\tGCC_OPTIMIZATION_LEVEL = 0;')
    out.append('\t\t\t\tONLY_ACTIVE_ARCH = YES;')
    out.append('\t\t\t\tSDKROOT = iphoneos;')
    out.append('\t\t\t\tSWIFT_OPTIMIZATION_LEVEL = "-Onone";')
    out.append('\t\t\t};')
    out.append('\t\t\tname = Debug;')
    out.append('\t\t};')

    out.append(f'\t\t{config_proj_release} /* Release */ = {{')
    out.append('\t\t\tisa = XCBuildConfiguration;')
    out.append('\t\t\tbuildSettings = {')
    out.append('\t\t\t\tALWAYS_SEARCH_USER_PATHS = NO;')
    out.append('\t\t\t\tCLANG_ENABLE_MODULES = YES;')
    out.append('\t\t\t\tCLANG_ENABLE_OBJC_ARC = YES;')
    out.append('\t\t\t\tCOPY_PHASE_STRIP = NO;')
    out.append('\t\t\t\tDEBUG_INFORMATION_FORMAT = "dwarf-with-dsym";')
    out.append('\t\t\t\tENABLE_NS_ASSERTIONS = NO;')
    out.append('\t\t\t\tGCC_OPTIMIZATION_LEVEL = s;')
    out.append('\t\t\t\tSDKROOT = iphoneos;')
    out.append('\t\t\t\tSWIFT_COMPILATION_MODE = "wholemodule";')
    out.append('\t\t\t\tSWIFT_OPTIMIZATION_LEVEL = "-O";')
    out.append('\t\t\t};')
    out.append('\t\t\tname = Release;')
    out.append('\t\t};')

    # Core target configurations
    out.append(f'\t\t{config_core_debug} /* Debug */ = {{')
    out.append('\t\t\tisa = XCBuildConfiguration;')
    out.append('\t\t\tbuildSettings = {')
    out.append('\t\t\t\tDEFINES_MODULE = YES;')
    out.append('\t\t\t\tDYLIB_COMPATIBILITY_VERSION = 1;')
    out.append('\t\t\t\tDYLIB_CURRENT_VERSION = 1;')
    out.append('\t\t\t\tDYLIB_INSTALL_NAME_BASE = "@rpath";')
    out.append('\t\t\t\tGENERATE_INFOPLIST_FILE = YES;')
    out.append('\t\t\t\tINSTALL_PATH = "$(LOCAL_LIBRARY_DIR)/Frameworks";')
    out.append('\t\t\t\tIPHONEOS_DEPLOYMENT_TARGET = 16.0;')
    out.append('\t\t\t\tLD_RUNPATH_SEARCH_PATHS = ( "$(inherited)", "@executable_path/Frameworks", "@loader_path/Frameworks" );')
    out.append('\t\t\t\tPRODUCT_BUNDLE_IDENTIFIER = com.roomscan.recorder.core;')
    out.append('\t\t\t\tPRODUCT_NAME = "$(TARGET_NAME)";')
    out.append('\t\t\t\tSKIP_INSTALL = YES;')
    out.append('\t\t\t\tSWIFT_VERSION = 5.0;')
    out.append('\t\t\t\tTARGETED_DEVICE_FAMILY = "1,2";')
    out.append('\t\t\t};')
    out.append('\t\t\tname = Debug;')
    out.append('\t\t};')

    out.append(f'\t\t{config_core_release} /* Release */ = {{')
    out.append('\t\t\tisa = XCBuildConfiguration;')
    out.append('\t\t\tbuildSettings = {')
    out.append('\t\t\t\tDEFINES_MODULE = YES;')
    out.append('\t\t\t\tDYLIB_COMPATIBILITY_VERSION = 1;')
    out.append('\t\t\t\tDYLIB_CURRENT_VERSION = 1;')
    out.append('\t\t\t\tDYLIB_INSTALL_NAME_BASE = "@rpath";')
    out.append('\t\t\t\tGENERATE_INFOPLIST_FILE = YES;')
    out.append('\t\t\t\tINSTALL_PATH = "$(LOCAL_LIBRARY_DIR)/Frameworks";')
    out.append('\t\t\t\tIPHONEOS_DEPLOYMENT_TARGET = 16.0;')
    out.append('\t\t\t\tLD_RUNPATH_SEARCH_PATHS = ( "$(inherited)", "@executable_path/Frameworks", "@loader_path/Frameworks" );')
    out.append('\t\t\t\tPRODUCT_BUNDLE_IDENTIFIER = com.roomscan.recorder.core;')
    out.append('\t\t\t\tPRODUCT_NAME = "$(TARGET_NAME)";')
    out.append('\t\t\t\tSKIP_INSTALL = YES;')
    out.append('\t\t\t\tSWIFT_VERSION = 5.0;')
    out.append('\t\t\t\tTARGETED_DEVICE_FAMILY = "1,2";')
    out.append('\t\t\t};')
    out.append('\t\t\tname = Release;')
    out.append('\t\t};')

    # App target configurations (with LD_RUNPATH_SEARCH_PATHS containing @executable_path/Frameworks)
    out.append(f'\t\t{config_app_debug} /* Debug */ = {{')
    out.append('\t\t\tisa = XCBuildConfiguration;')
    out.append('\t\t\tbuildSettings = {')
    out.append('\t\t\t\tCODE_SIGN_STYLE = Automatic;')
    out.append('\t\t\t\tCURRENT_PROJECT_VERSION = 1;')
    out.append('\t\t\t\tGENERATE_INFOPLIST_FILE = NO;')
    out.append('\t\t\t\tINFOPLIST_FILE = Info.plist;')
    out.append('\t\t\t\tIPHONEOS_DEPLOYMENT_TARGET = 16.0;')
    out.append('\t\t\t\tLD_RUNPATH_SEARCH_PATHS = ( "$(inherited)", "@executable_path/Frameworks" );')
    out.append('\t\t\t\tMARKETING_VERSION = 1.0.0;')
    out.append('\t\t\t\tPRODUCT_BUNDLE_IDENTIFIER = com.roomscan.recorder;')
    out.append('\t\t\t\tPRODUCT_NAME = "$(TARGET_NAME)";')
    out.append('\t\t\t\tSWIFT_EMIT_LOC_STRINGS = YES;')
    out.append('\t\t\t\tSWIFT_VERSION = 5.0;')
    out.append('\t\t\t\tTARGETED_DEVICE_FAMILY = "1,2";')
    out.append('\t\t\t};')
    out.append('\t\t\tname = Debug;')
    out.append('\t\t};')

    out.append(f'\t\t{config_app_release} /* Release */ = {{')
    out.append('\t\t\tisa = XCBuildConfiguration;')
    out.append('\t\t\tbuildSettings = {')
    out.append('\t\t\t\tCODE_SIGN_STYLE = Automatic;')
    out.append('\t\t\t\tCURRENT_PROJECT_VERSION = 1;')
    out.append('\t\t\t\tGENERATE_INFOPLIST_FILE = NO;')
    out.append('\t\t\t\tINFOPLIST_FILE = Info.plist;')
    out.append('\t\t\t\tIPHONEOS_DEPLOYMENT_TARGET = 16.0;')
    out.append('\t\t\t\tLD_RUNPATH_SEARCH_PATHS = ( "$(inherited)", "@executable_path/Frameworks" );')
    out.append('\t\t\t\tMARKETING_VERSION = 1.0.0;')
    out.append('\t\t\t\tPRODUCT_BUNDLE_IDENTIFIER = com.roomscan.recorder;')
    out.append('\t\t\t\tPRODUCT_NAME = "$(TARGET_NAME)";')
    out.append('\t\t\t\tSWIFT_EMIT_LOC_STRINGS = YES;')
    out.append('\t\t\t\tSWIFT_VERSION = 5.0;')
    out.append('\t\t\t\tTARGETED_DEVICE_FAMILY = "1,2";')
    out.append('\t\t\t};')
    out.append('\t\t\tname = Release;')
    out.append('\t\t};')
    out.append('/* End XCBuildConfiguration section */')

    # XCConfigurationList
    out.append('\n/* Begin XCConfigurationList section */')
    out.append(f'\t\t{config_list_proj} /* Build configuration list for PBXProject "RoomScanRecorder" */ = {{')
    out.append('\t\t\tisa = XCConfigurationList;')
    out.append('\t\t\tbuildConfigurations = (')
    out.append(f'\t\t\t\t{config_proj_debug} /* Debug */,')
    out.append(f'\t\t\t\t{config_proj_release} /* Release */,')
    out.append('\t\t\t);')
    out.append('\t\t\tdefaultConfigurationIsVisible = 0;')
    out.append('\t\t\tdefaultConfigurationName = Release;')
    out.append('\t\t};')

    out.append(f'\t\t{config_list_target_core} /* Build configuration list for PBXNativeTarget "RoomScanRecorderCore" */ = {{')
    out.append('\t\t\tisa = XCConfigurationList;')
    out.append('\t\t\tbuildConfigurations = (')
    out.append(f'\t\t\t\t{config_core_debug} /* Debug */,')
    out.append(f'\t\t\t\t{config_core_release} /* Release */,')
    out.append('\t\t\t);')
    out.append('\t\t\tdefaultConfigurationIsVisible = 0;')
    out.append('\t\t\tdefaultConfigurationName = Release;')
    out.append('\t\t};')

    out.append(f'\t\t{config_list_target_app} /* Build configuration list for PBXNativeTarget "RoomScanRecorder" */ = {{')
    out.append('\t\t\tisa = XCConfigurationList;')
    out.append('\t\t\tbuildConfigurations = (')
    out.append(f'\t\t\t\t{config_app_debug} /* Debug */,')
    out.append(f'\t\t\t\t{config_app_release} /* Release */,')
    out.append('\t\t\t);')
    out.append('\t\t\tdefaultConfigurationIsVisible = 0;')
    out.append('\t\t\tdefaultConfigurationName = Release;')
    out.append('\t\t};')
    out.append('/* End XCConfigurationList section */')

    out.append('\t};')
    out.append(f'\trootObject = {project_id} /* Project object */;')
    out.append('}')
    return '\n'.join(out) + '\n', target_app, target_core


def generate_xcscheme(target_app_id: str, target_core_id: str) -> str:
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<Scheme
   LastUpgradeVersion = "1500"
   version = "1.7">
   <BuildAction
      parallelizeBuildables = "YES"
      buildImplicitDependencies = "YES">
      <BuildActionEntries>
         <BuildActionEntry
            buildForTesting = "YES"
            buildForRunning = "YES"
            buildForProfiling = "YES"
            buildForArchiving = "YES"
            buildForAnalyzing = "YES">
            <BuildableReference
               BuildableIdentifier = "primary"
               BlueprintIdentifier = "{target_core_id}"
               BuildableName = "RoomScanRecorderCore.framework"
               BlueprintName = "RoomScanRecorderCore"
               ReferencedContainer = "container:RoomScanRecorder.xcodeproj">
            </BuildableReference>
         </BuildActionEntry>
         <BuildActionEntry
            buildForTesting = "YES"
            buildForRunning = "YES"
            buildForProfiling = "YES"
            buildForArchiving = "YES"
            buildForAnalyzing = "YES">
            <BuildableReference
               BuildableIdentifier = "primary"
               BlueprintIdentifier = "{target_app_id}"
               BuildableName = "RoomScanRecorder.app"
               BlueprintName = "RoomScanRecorder"
               ReferencedContainer = "container:RoomScanRecorder.xcodeproj">
            </BuildableReference>
         </BuildActionEntry>
      </BuildActionEntries>
   </BuildAction>
   <LaunchAction
      buildConfiguration = "Debug"
      selectedDebuggerIdentifier = "Xcode.DebuggerFoundation.Debugger.LLDB"
      selectedLauncherIdentifier = "Xcode.DebuggerFoundation.Launcher.LLDB"
      launchStyle = "0"
      useCustomWorkingDirectory = "NO"
      ignoresPersistentStateOnLaunch = "NO"
      debugDocumentVersioning = "YES"
      debugServiceExtension = "internal"
      allowLocationSimulation = "YES">
      <BuildableProductRunnable
         runnableDebuggingMode = "0">
         <BuildableReference
            BuildableIdentifier = "primary"
            BlueprintIdentifier = "{target_app_id}"
            BuildableName = "RoomScanRecorder.app"
            BlueprintName = "RoomScanRecorder"
            ReferencedContainer = "container:RoomScanRecorder.xcodeproj">
         </BuildableReference>
      </BuildableProductRunnable>
   </LaunchAction>
   <ArchiveAction
      buildConfiguration = "Release"
      revealArchiveInOrganizer = "YES">
   </ArchiveAction>
</Scheme>
'''


if __name__ == '__main__':
    base_dir = os.path.dirname(os.path.abspath(__file__))
    proj_dir = os.path.join(base_dir, 'RoomScanRecorder.xcodeproj')
    target_path = os.path.join(proj_dir, 'project.pbxproj')
    scheme_path = os.path.join(proj_dir, 'xcshareddata', 'xcschemes', 'RoomScanRecorder.xcscheme')

    os.makedirs(proj_dir, exist_ok=True)
    os.makedirs(os.path.dirname(scheme_path), exist_ok=True)

    content, target_app_id, target_core_id = generate_pbxproj()
    with open(target_path, 'w', encoding='utf-8') as f:
        f.write(content)

    scheme_xml = generate_xcscheme(target_app_id, target_core_id)
    with open(scheme_path, 'w', encoding='utf-8') as f:
        f.write(scheme_xml)

    print(f'Successfully generated valid two-target Xcode project with Embed Frameworks at {target_path}')
    print(f'Successfully generated shared scheme at {scheme_path}')
