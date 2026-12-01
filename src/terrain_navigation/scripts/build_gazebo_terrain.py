#!/usr/bin/env python3
"""Generate a bounded Gazebo terrain mesh from georeferenced DEM/RGB rasters."""
import argparse
import io
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
from xml.dom import minidom

try:
    import numpy as np
    from osgeo import gdal, osr
    from PIL import Image
except ImportError as exc:
    sys.exit("Missing dependency {}. Install: sudo apt install python3-gdal python3-numpy python3-pil".format(exc))

ROOT = Path(__file__).resolve().parents[1]
DEFAULTS = {
    "dem": ROOT / "resources/davosdorf.tif",
    "color": ROOT / "resources/davosdorf_color.tif",
    "world_template": ROOT / "resources/davosdorf.world",
    "output_world": ROOT / "resources/davosdorf_terrain.world",
    "output_dir": ROOT / "resources/gazebo_terrain",
}
IMAGE_SIZE = 1025


def resample_grid(data, x, y):
    """Bilinearly sample a raster on one-dimensional source pixel axes."""
    in_h, in_w = data.shape[:2]
    x = np.clip(np.asarray(x, dtype=np.float64), 0, in_w-1)
    y = np.clip(np.asarray(y, dtype=np.float64), 0, in_h-1)
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    x1, y1 = np.minimum(x0 + 1, in_w - 1), np.minimum(y0 + 1, in_h - 1)
    dx, dy = (x - x0)[None, :], (y - y0)[:, None]
    if data.ndim == 2:
        a, b = data[y0[:, None], x0[None, :]], data[y0[:, None], x1[None, :]]
        c, d = data[y1[:, None], x0[None, :]], data[y1[:, None], x1[None, :]]
        return a*(1-dx)*(1-dy) + b*dx*(1-dy) + c*(1-dx)*dy + d*dx*dy
    dx, dy = dx[:, :, None], dy[:, :, None]
    a, b = data[y0[:, None], x0[None, :], :], data[y0[:, None], x1[None, :], :]
    c, d = data[y1[:, None], x0[None, :], :], data[y1[:, None], x1[None, :], :]
    return a*(1-dx)*(1-dy) + b*dx*(1-dy) + c*(1-dx)*dy + d*dx*dy

def sample(data, x, y):
    h, w = data.shape[:2]
    x, y = min(max(float(x), 0), w-1), min(max(float(y), 0), h-1)
    x0, y0 = int(math.floor(x)), int(math.floor(y))
    x1, y1 = min(x0+1, w-1), min(y0+1, h-1)
    dx, dy = x-x0, y-y0
    return (data[y0,x0]*(1-dx)*(1-dy) + data[y0,x1]*dx*(1-dy)
            + data[y1,x0]*(1-dx)*dy + data[y1,x1]*dx*dy)


def write_terrain_mesh(path, heights, world_x, world_y, texture_name):
    """Write one indexed, textured surface; no skirt, padding, or outside faces."""
    rows, cols = heights.shape
    xx, yy = np.meshgrid(world_x, world_y)
    positions = np.column_stack((xx.ravel(), yy.ravel(), heights.ravel()))
    dz_dy, dz_dx = np.gradient(heights, world_y, world_x)
    normals = np.column_stack((-dz_dx.ravel(), -dz_dy.ravel(), np.ones(heights.size)))
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    uu, vv = np.meshgrid((world_x - world_x[0]) / (world_x[-1] - world_x[0]),
                          (world_y - world_y[-1]) / (world_y[0] - world_y[-1]))
    uv = np.column_stack((uu.ravel(), vv.ravel()))
    index = np.arange(rows * cols, dtype=np.int32).reshape(rows, cols)
    tl, tr = index[:-1, :-1].ravel(), index[:-1, 1:].ravel()
    bl, br = index[1:, :-1].ravel(), index[1:, 1:].ravel()
    # Row indices increase southward. These triangles face upward in world Z.
    faces = np.stack((tl, bl, tr, tr, bl, br), axis=1).reshape(-1, 3)

    root = ET.Element("COLLADA", {"xmlns": "http://www.collada.org/2005/11/COLLADASchema", "version": "1.4.1"})
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "unit", {"name": "meter", "meter": "1"})
    ET.SubElement(asset, "up_axis").text = "Z_UP"
    images = ET.SubElement(root, "library_images")
    image = ET.SubElement(images, "image", {"id": "terrain-image"})
    ET.SubElement(image, "init_from").text = texture_name
    effects = ET.SubElement(root, "library_effects")
    effect = ET.SubElement(effects, "effect", {"id": "terrain-effect"})
    profile = ET.SubElement(effect, "profile_COMMON")
    param = ET.SubElement(profile, "newparam", {"sid": "terrain-surface"})
    surface = ET.SubElement(param, "surface", {"type": "2D"})
    ET.SubElement(surface, "init_from").text = "terrain-image"
    param = ET.SubElement(profile, "newparam", {"sid": "terrain-sampler"})
    sampler = ET.SubElement(param, "sampler2D")
    ET.SubElement(sampler, "source").text = "terrain-surface"
    technique = ET.SubElement(profile, "technique", {"sid": "common"})
    shader = ET.SubElement(technique, "lambert")
    diffuse = ET.SubElement(shader, "diffuse")
    ET.SubElement(diffuse, "texture", {"texture": "terrain-sampler", "texcoord": "UVSET0"})
    materials = ET.SubElement(root, "library_materials")
    material = ET.SubElement(materials, "material", {"id": "terrain-material"})
    ET.SubElement(material, "instance_effect", {"url": "#terrain-effect"})
    geometries = ET.SubElement(root, "library_geometries")
    geometry = ET.SubElement(geometries, "geometry", {"id": "terrain-geometry"})
    mesh = ET.SubElement(geometry, "mesh")
    for name, values, coordinates in (("positions", positions, "XYZ"), ("normals", normals, "XYZ"),
                                       ("uv", uv, "ST")):
        source = ET.SubElement(mesh, "source", {"id": "terrain-" + name})
        array = ET.SubElement(source, "float_array", {"id": "terrain-" + name + "-array", "count": str(values.size)})
        buffer = io.StringIO()
        np.savetxt(buffer, values, fmt="%.9f")
        array.text = buffer.getvalue()
        accessor = ET.SubElement(ET.SubElement(source, "technique_common"), "accessor", {
            "source": "#terrain-" + name + "-array", "count": str(len(values)), "stride": str(len(coordinates))})
        for coordinate in coordinates:
            ET.SubElement(accessor, "param", {"name": coordinate, "type": "float"})
    vertices = ET.SubElement(mesh, "vertices", {"id": "terrain-vertices"})
    ET.SubElement(vertices, "input", {"semantic": "POSITION", "source": "#terrain-positions"})
    triangles = ET.SubElement(mesh, "triangles", {"count": str(len(faces)), "material": "terrain-material"})
    for offset, (semantic, source) in enumerate((("VERTEX", "vertices"), ("NORMAL", "normals"), ("TEXCOORD", "uv"))):
        attributes = {"semantic": semantic, "source": "#terrain-" + source, "offset": str(offset)}
        if semantic == "TEXCOORD":
            attributes["set"] = "0"
        ET.SubElement(triangles, "input", attributes)
    buffer = io.StringIO()
    # Gazebo Classic expects an interleaved index for each input semantic.
    np.savetxt(buffer, np.repeat(faces, 3, axis=1), fmt="%d")
    ET.SubElement(triangles, "p").text = buffer.getvalue()
    scenes = ET.SubElement(root, "library_visual_scenes")
    visual_scene = ET.SubElement(scenes, "visual_scene", {"id": "terrain-scene"})
    node = ET.SubElement(visual_scene, "node", {"id": "terrain-node"})
    instance = ET.SubElement(node, "instance_geometry", {"url": "#terrain-geometry"})
    binding = ET.SubElement(ET.SubElement(instance, "bind_material"), "technique_common")
    instance_material = ET.SubElement(binding, "instance_material", {
        "symbol": "terrain-material", "target": "#terrain-material"})
    ET.SubElement(instance_material, "bind_vertex_input", {
        "semantic": "UVSET0", "input_semantic": "TEXCOORD", "input_set": "0"})
    ET.SubElement(ET.SubElement(root, "scene"), "instance_visual_scene", {"url": "#terrain-scene"})
    ET.ElementTree(root).write(str(path), encoding="utf-8", xml_declaration=True)


def strip_whitespace(node):
    if node.text is not None and not node.text.strip():
        node.text = None
    if node.tail is not None and not node.tail.strip():
        node.tail = None
    for child in node:
        strip_whitespace(child)

def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name, default in DEFAULTS.items():
        p.add_argument("--" + name.replace("_", "-"), type=Path, default=default)
    p.add_argument("--image-size", type=int, default=IMAGE_SIZE,
                   help="target maximum mesh vertices per side, plus a launch-origin anchor")
    p.add_argument("--flip-rows", action="store_true",
                   help="flip north/south if required by your Gazebo image orientation")
    a = p.parse_args()
    if a.image_size < 3:
        p.error("--image-size must be at least 3")
    for name in ("dem", "color", "world_template"):
        if not getattr(a, name).is_file():
            p.error("input file not found: {}".format(getattr(a, name)))

    xml_parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.parse(str(a.world_template), xml_parser).getroot()
    world = root.find("world")
    spherical = world.find("spherical_coordinates") if world is not None else None
    if spherical is None:
        p.error("world template must have <spherical_coordinates>")
    lat = float(spherical.findtext("latitude_deg"))
    lon = float(spherical.findtext("longitude_deg"))
    world_alt = float(spherical.findtext("elevation"))

    dem = gdal.Open(str(a.dem), gdal.GA_ReadOnly)
    if dem is None or dem.RasterCount != 1:
        p.error("DEM must be a readable single-band raster")
    gt = dem.GetGeoTransform()
    if abs(gt[2]) > 1e-9 or abs(gt[4]) > 1e-9 or gt[1] <= 0 or gt[5] >= 0:
        p.error("DEM must be a north-up raster with positive X and negative Y pixel spacing")
    src = dem.ReadAsArray().astype(np.float64)
    nodata = dem.GetRasterBand(1).GetNoDataValue()
    valid = np.isfinite(src)
    if nodata is not None:
        valid &= src != nodata
    if not valid.all():
        p.error("DEM contains NoData cells; fill them before building terrain")

    source_srs, geo_srs = osr.SpatialReference(), osr.SpatialReference()
    source_srs.ImportFromWkt(dem.GetProjection())
    geo_srs.ImportFromEPSG(4326)
    source_srs.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    geo_srs.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    tx = osr.CoordinateTransformation(geo_srs, source_srs)
    origin_e, origin_n, _ = tx.TransformPoint(lon, lat)
    height, width = src.shape
    px = (origin_e - gt[0])/gt[1] - 0.5
    py = (origin_n - gt[3])/gt[5] - 0.5
    if not (0 <= px <= width-1 and 0 <= py <= height-1):
        p.error("world GPS origin is outside DEM (pixel {:.2f}, {:.2f})".format(px, py))

    # Use a triangle mesh: ODE heightmaps cannot reliably offset their collision
    # in XY. A mesh preserves the original rectangular footprint and origin
    # without filling any space beyond the DEM's outer pixel edges.
    raster_x_min = gt[0] - origin_e
    raster_x_max = gt[0] + gt[1]*width - origin_e
    raster_y_min = gt[3] + gt[5]*height - origin_n
    raster_y_max = gt[3] - origin_n
    cols, rows = min(width + 1, a.image_size), min(height + 1, a.image_size)
    world_x = np.linspace(raster_x_min, raster_x_max, cols)
    world_y = np.linspace(raster_y_max, raster_y_min, rows)
    # Anchor the launch point to a vertex so mesh triangulation cannot move its height.
    world_x = np.unique(np.append(world_x, 0.0))
    world_y = np.unique(np.append(world_y, 0.0))[::-1]
    cols, rows = len(world_x), len(world_y)
    src_x = (origin_e + world_x - gt[0])/gt[1] - 0.5
    src_y = (origin_n + world_y - gt[3])/gt[5] - 0.5
    heights = resample_grid(src, src_x, src_y)
    if a.flip_rows:
        heights = heights[::-1, :]
    zmin, zmax = float(src.min()), float(src.max())
    if zmax <= zmin:
        p.error("DEM has no elevation variation")
    origin_h = float(sample(src, px, py))

    a.output_dir.mkdir(parents=True, exist_ok=True)
    # Inspection image only. Gazebo collisions use the unquantized mesh below.
    gray = np.rint((src-zmin)/(zmax-zmin)*65535).astype(np.uint16)
    if a.flip_rows:
        gray = gray[::-1, :]
    height_path = a.output_dir / "davosdorf_heightmap.png"
    Image.fromarray(gray).save(str(height_path))

    color_ds = gdal.Open(str(a.color), gdal.GA_ReadOnly)
    if color_ds is None or color_ds.RasterCount < 3:
        p.error("color raster must contain RGB bands")
    color_gt = color_ds.GetGeoTransform()
    if (color_ds.RasterXSize != width or color_ds.RasterYSize != height or
            any(abs(x-y) > 1e-9 for x, y in zip(color_gt, gt)) or
            color_ds.GetProjection() != dem.GetProjection()):
        p.error("color raster must share the DEM grid and projection")
    rgb_src = np.stack([color_ds.GetRasterBand(i).ReadAsArray() for i in (1,2,3)], axis=-1)
    rgb = np.clip(rgb_src, 0, 255).astype(np.uint8)
    if a.flip_rows:
        rgb = rgb[::-1, :, :]
    color_path = a.output_dir / "davosdorf_orthophoto.png"
    Image.fromarray(rgb, mode="RGB").save(str(color_path))

    mesh_path = a.output_dir / "davosdorf_terrain.dae"
    write_terrain_mesh(mesh_path, heights - origin_h, world_x, world_y, color_path.name)
    # Drop the flat asphalt floor; preserve the existing GPS/world settings.
    for include in list(world.findall("include")):
        if (include.findtext("uri") or "").strip() in ("model://asphalt_plane", "model://ground_plane"):
            world.remove(include)
    for old_model in list(world.findall("model")):
        if old_model.get("name") == "davosdorf_terrain":
            world.remove(old_model)

    model = ET.SubElement(world, "model", {"name": "davosdorf_terrain"})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "terrain_link"})
    ET.SubElement(link, "pose").text = "0 0 0 0 0 0"
    for tag, name in (("collision","terrain_collision"), ("visual","terrain_visual")):
        obj = ET.SubElement(link, tag, {"name": name})
        geom = ET.SubElement(obj, "geometry")
        mesh = ET.SubElement(geom, "mesh")
        ET.SubElement(mesh, "uri").text = mesh_path.resolve().as_uri()
        # Keep the COLLADA texture material. An SDF color-only material replaces
        # it in Gazebo Classic, making the whole terrain appear white.

    strip_whitespace(root)
    pretty = minidom.parseString(ET.tostring(root, encoding="utf-8")).toprettyxml(
        indent="  ", encoding="utf-8")
    a.output_world.parent.mkdir(parents=True, exist_ok=True)
    a.output_world.write_bytes(pretty)
    print("Generated world: {}".format(a.output_world))
    print("Terrain mesh: {} ({}x{} vertices, unquantized DEM heights)".format(mesh_path, cols, rows))
    print("Height inspection PNG: {} ({}x{}, 16-bit)".format(height_path, width, height))
    print("Orthophoto: {}".format(color_path))
    print("Terrain footprint: {:.1f}x{:.1f} m; relief {:.1f} m".format(
        raster_x_max-raster_x_min, raster_y_max-raster_y_min, zmax-zmin))
    print("World bounds: x=[{:.6f}, {:.6f}], y=[{:.6f}, {:.6f}] m; no outside geometry.".format(
        raster_x_min, raster_x_max, raster_y_min, raster_y_max))
    print("DEM at GPS origin: {:.2f} m; world datum: {:.7f}, {:.7f}, {:.2f} m".format(
        origin_h, lat, lon, world_alt))
    print("Height offset aligns the terrain beneath the launch point to local z ~= 0.")


if __name__ == "__main__":
    main()
