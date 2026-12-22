"""Read-only browser smoke test for a local studio with at least one reconstructed room."""
import argparse
import json
from pathlib import Path

from playwright.sync_api import sync_playwright

root = Path(__file__).resolve().parents[1]
cli = argparse.ArgumentParser()
cli.add_argument("--port", type=int, default=8000)
cli.add_argument("--out", type=Path, default=root/"outputs/T009/web-smoke")
args = cli.parse_args()
origin = f"http://127.0.0.1:{args.port}"
args.out.mkdir(exist_ok=True, parents=True)
errors, meshes = [], []


def snap(name):
    assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
    page.screenshot(path=str(args.out / f"{name}.png"), full_page=True)


with sync_playwright() as pw:
    browser = pw.chromium.launch(channel="chrome", headless=True, args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
    page = browser.new_page(viewport={"width":1440, "height":940})
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.on("request", lambda r: meshes.append(r.url) if r.url.endswith("/files/mesh") else None)
    def on_response(r):
        if r.status >= 400:
            errors.append(f"{r.status} {r.url}")
    page.on("response", on_response)
    page.set_default_timeout(60000)
    runs = page.request.get(origin+"/api/studio/runs").json()["runs"]
    sample = next((r for r in runs if r["stage"]=="done"), None)
    assert sample, "Cần ít nhất một lượt Studio đã dựng thành công."
    sample = page.request.get(origin+"/api/studio/runs/"+sample["id"]).json()
    page.goto(origin+"/")
    page.locator(".flow-list a").first.wait_for()
    assert not page.locator(".ar-result").count()
    snap("start")
    page.get_by_role("button",name="ZIP iPhone").click()
    assert page.locator("input[name=scan]").count()==1
    assert not page.locator("select[name=depth_mode]").is_visible()
    page.get_by_role("button",name="Phòng mẫu").click()
    if page.locator(".flow-gallery button").count():
        page.locator(".flow-gallery button").first.click()
        if page.get_by_label("Không LiDAR").is_enabled():
            page.get_by_label("Không LiDAR").check()
            assert not page.locator("select[name=clean]").is_visible()
    page.set_viewport_size({"width":390, "height":844})
    snap("mobile-start")
    page.set_viewport_size({"width":1440, "height":940})
    page.goto(origin+"/?run="+sample["id"])
    page.locator(".viewer-meta").wait_for()
    page.wait_for_function("() => document.querySelector('canvas')?.width > 100")
    snap("web-"+str(args.port))
    slider = page.get_by_label("Độ cao mặt cắt")
    slider.fill("45")
    page.get_by_label("Cắt trần").uncheck()
    page.get_by_label("Cắt trần").check()
    assert len(meshes)==1, meshes
    if sample["files"].get("boxes"):
        page.locator(".ar-tabs").get_by_text("Nhận diện",exact=True).click()
        details = page.locator(".ar-pipeline .ar-original")
        details.wait_for()
        if not details.evaluate("element => element.open"):
            details.locator("summary").click()
        page.wait_for_function("() => document.querySelector('.ar-evidence img')?.naturalWidth > 0")
        snap("detections")
    page.locator(".ar-head button").click()
    fields = page.locator(".ar-edit-panel input[type=number]")
    fields.first.wait_for()
    manual = not fields.first.input_value()
    if manual:
        for i, value in enumerate(["4000","3600","2800"]):
            fields.nth(i).fill(value)
    original = json.loads(page.locator('a[download^="room-"]').evaluate(
        "a => decodeURIComponent(a.href.split(',')[1])"))["scene"]
    page.get_by_text("+ Cửa đi",exact=True).click()
    width = page.locator(".ar-edit-panel input[type=number]").first
    width.fill("200")
    assert page.locator(".ar-edit-panel .ar-primary").is_disabled()
    width.fill(str(original["width_mm"]))
    page.locator(".ar-edit-panel input[type=checkbox]").check()
    assert page.locator(".ar-edit-panel .ar-primary").is_enabled()
    with page.expect_download() as download:
        page.get_by_text("Tải mặt bằng đã sửa",exact=False).click()
    scene = json.loads(download.value.path().read_text())["scene"]
    assert scene["width_mm"]==original["width_mm"] and any(o["kind"]=="door" for o in scene["openings"])
    assert scene["id"]==original["id"]
    assert scene.get("footprint_mm")==original.get("footprint_mm")
    snap("edit")
    page.set_viewport_size({"width":390, "height":844})
    snap("mobile")
    page.set_viewport_size({"width":1440, "height":940})
    for route in ["/?view=design","/scan/","/?view=rgbd"]:
        page.goto(origin+route,wait_until="networkidle")
        print(page.title(), route)
    browser.close()
assert not errors, errors
print("OK",sample["id"],"mesh downloads",len(meshes))
