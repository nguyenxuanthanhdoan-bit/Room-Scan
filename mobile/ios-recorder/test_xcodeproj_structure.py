#!/usr/bin/env python3
"""
Automated verification test for RoomScanRecorder.xcodeproj structure:
- Syntax validity (plutil -lint)
- Core framework target definition
- App application target definition
- PBXTargetDependency linkage
- PBXFrameworksBuildPhase library linkage
- PBXCopyFilesBuildPhase (Embed Frameworks) with dstSubfolderSpec=10 and CodeSignOnCopy
- Dynamic linker search paths (@executable_path/Frameworks)
"""
import os
import subprocess
import sys
import xml.etree.ElementTree as ET


def verify_xcodeproj(pbx_path):
    print(f"=== Verifying Xcode project structure: {pbx_path} ===")
    proj_dir = os.path.dirname(pbx_path)
    base_dir = os.path.dirname(proj_dir)

    # 1. Syntax check via plutil
    res = subprocess.run(["plutil", "-lint", pbx_path], capture_output=True, text=True)
    if res.returncode != 0:
        print(f"✖ FAILED: plutil -lint failed: {res.stderr}")
        return False
    print("✔ plutil -lint: OK (Valid OpenStep plist format)")

    with open(pbx_path, "r", encoding="utf-8") as f:
        content = f.read()

    # 2. Check Core Target & Info.plist generation
    if 'productType = "com.apple.product-type.framework"' not in content:
        print("✖ FAILED: Missing RoomScanRecorderCore framework productType")
        return False
    if 'GENERATE_INFOPLIST_FILE = YES;' not in content:
        print("✖ FAILED: Core framework target missing GENERATE_INFOPLIST_FILE = YES")
        return False
    print("✔ Target 'RoomScanRecorderCore' defined with productType framework & GENERATE_INFOPLIST_FILE = YES")

    # 3. Check App Target & App Info.plist
    if 'productType = "com.apple.product-type.application"' not in content:
        print("✖ FAILED: Missing RoomScanRecorder application productType")
        return False
    app_plist = os.path.join(base_dir, "Info.plist")
    if not os.path.isfile(app_plist):
        print(f"✖ FAILED: Missing App Info.plist at {app_plist}")
        return False
    res_plist = subprocess.run(["plutil", "-lint", app_plist], capture_output=True, text=True)
    if res_plist.returncode != 0:
        print(f"✖ FAILED: App Info.plist plutil -lint failed: {res_plist.stderr}")
        return False
    print("✔ Target 'RoomScanRecorder' defined with productType application & valid Info.plist")

    # 4. Check Target Dependency
    if 'isa = PBXTargetDependency' not in content or 'remoteInfo = RoomScanRecorderCore' not in content:
        print("✖ FAILED: Missing PBXTargetDependency from App to Core framework")
        return False
    print("✔ Target dependency: App depends on Core framework")

    # 5. Check Frameworks Linking Phase
    if 'RoomScanRecorderCore.framework in Frameworks' not in content:
        print("✖ FAILED: App does not link RoomScanRecorderCore.framework in Frameworks phase")
        return False
    print("✔ Link phase: App links RoomScanRecorderCore.framework")

    # 6. Check Embed Frameworks Phase (PBXCopyFilesBuildPhase with dstSubfolderSpec = 10)
    if 'dstSubfolderSpec = 10' not in content:
        print("✖ FAILED: Missing dstSubfolderSpec = 10 (Frameworks subfolder)")
        return False
    if 'name = "Embed Frameworks"' not in content and '/* Embed Frameworks */' not in content:
        print("✖ FAILED: Missing Embed Frameworks phase")
        return False
    if 'CodeSignOnCopy' not in content:
        print("✖ FAILED: Missing CodeSignOnCopy attribute on embedded framework")
        return False
    print("✔ Embed phase: PBXCopyFilesBuildPhase embeds Core framework with CodeSignOnCopy (dstSubfolderSpec = 10)")

    # 7. Check LD_RUNPATH_SEARCH_PATHS
    if '@executable_path/Frameworks' not in content:
        print("✖ FAILED: Missing @executable_path/Frameworks in LD_RUNPATH_SEARCH_PATHS")
        return False
    print("✔ Rpath: App configured with @executable_path/Frameworks")

    # 8. Check shared scheme for xcodebuild -scheme RoomScanRecorder
    scheme_path = os.path.join(proj_dir, "xcshareddata", "xcschemes", "RoomScanRecorder.xcscheme")
    if not os.path.isfile(scheme_path):
        print(f"✖ FAILED: Missing shared scheme at {scheme_path}")
        return False
    try:
        tree = ET.parse(scheme_path)
        scheme_text = ET.tostring(tree.getroot(), encoding="unicode")
        if "RoomScanRecorder.app" not in scheme_text or "RoomScanRecorderCore.framework" not in scheme_text:
            print("✖ FAILED: Shared scheme missing App or Core target references")
            return False
    except ET.ParseError as e:
        print(f"✖ FAILED: Shared scheme XML parse error: {e}")
        return False
    print("✔ Shared scheme: RoomScanRecorder.xcscheme valid XML for xcodebuild CLI")

    print("=== ALL XCODE PROJECT STRUCTURE CHECKS PASSED SUCCESSFULLY ===")
    return True

if __name__ == '__main__':
    base_dir = os.path.dirname(os.path.abspath(__file__))
    pbx = os.path.join(base_dir, "RoomScanRecorder.xcodeproj", "project.pbxproj")
    if not verify_xcodeproj(pbx):
        sys.exit(1)
