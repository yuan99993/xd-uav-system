#!/usr/bin/env python3
"""Regression checks for terrain bounds, texture registration, and mesh winding."""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from osgeo import gdal, osr
from PIL import Image


class BoundedTerrainTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.directory = Path(cls.temp.name)
        cls.script = Path(__file__).with_name("build_gazebo_terrain.py")
        srs, geographic = osr.SpatialReference(), osr.SpatialReference()
        srs.ImportFromEPSG(21781)
        geographic.ImportFromEPSG(4326)
        for spatial in (srs, geographic):
            spatial.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
        east, north, _ = osr.CoordinateTransformation(geographic, srs).TransformPoint(9.847215, 46.812305)
        transform = (east - 30, 10, 0, north + 20, 0, -10)
        rr, cc = np.indices((4, 6))
        cls.elevation = (100 + rr * 3 + cc * 2).astype(np.float32)
        cls.rgb = np.stack((rr * 40, cc * 30, rr * 20 + cc * 10), axis=-1).astype(np.uint8)
        for name, data in (("dem", cls.elevation), ("color", cls.rgb)):
            bands = 1 if data.ndim == 2 else 3
            raster = gdal.GetDriverByName("GTiff").Create(str(cls.directory / (name + ".tif")), 6, 4, bands,
                                                        gdal.GDT_Float32 if bands == 1 else gdal.GDT_Byte)
            raster.SetGeoTransform(transform)
            raster.SetProjection(srs.ExportToWkt())
            for band in range(bands):
                raster.GetRasterBand(band + 1).WriteArray(data if bands == 1 else data[:, :, band])
            raster = None
        (cls.directory / "template.world").write_text(
            '<sdf version="1.5"><world name="default"><spherical_coordinates>'
            '<surface_model>EARTH_WGS84</surface_model><latitude_deg>46.812305</latitude_deg>'
            '<longitude_deg>9.847215</longitude_deg><elevation>1561.23</elevation>'
            '</spherical_coordinates></world></sdf>')
        cls.command = [sys.executable, str(cls.script), "--dem", str(cls.directory / "dem.tif"),
                       "--color", str(cls.directory / "color.tif"), "--world-template",
                       str(cls.directory / "template.world"), "--output-world", str(cls.directory / "terrain.world"),
                       "--output-dir", str(cls.directory / "assets")]
        subprocess.run(cls.command, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        cls.mesh = ET.parse(cls.directory / "assets/davosdorf_terrain.dae")
        cls.ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
        cls.positions = np.fromstring(cls.mesh.find('.//c:float_array[@id="terrain-positions-array"]', cls.ns).text,
                                      sep=" ").reshape(-1, 3)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_surface_stops_at_original_raster_edges(self):
        np.testing.assert_allclose(self.positions[:, :2].min(axis=0), [-30, -20], atol=1e-6)
        np.testing.assert_allclose(self.positions[:, :2].max(axis=0), [30, 20], atol=1e-6)
        self.assertGreaterEqual(len(self.positions), 7 * 5)

    def test_texture_is_original_rectangle_without_edge_padding(self):
        texture = np.array(Image.open(self.directory / "assets/davosdorf_orthophoto.png"))
        np.testing.assert_array_equal(texture, self.rgb)
        uv = np.fromstring(self.mesh.find('.//c:float_array[@id="terrain-uv-array"]', self.ns).text,
                           sep=" ").reshape(-1, 2)
        np.testing.assert_allclose(uv[0], [0, 1])
        np.testing.assert_allclose(uv[-1], [1, 0])
        np.testing.assert_allclose(uv[:, 0], (self.positions[:, 0] + 30) / 60, atol=1e-7)
        np.testing.assert_allclose(uv[:, 1], (self.positions[:, 1] + 20) / 40, atol=1e-7)

    def test_upward_triangles_and_launch_ground_alignment(self):
        indices = np.fromstring(self.mesh.find('.//c:triangles/c:p', self.ns).text,
                                sep=" ", dtype=int).reshape(-1, 3, 3)
        np.testing.assert_array_equal(indices[:, :, 0], indices[:, :, 1])
        np.testing.assert_array_equal(indices[:, :, 0], indices[:, :, 2])
        faces = indices[:, :, 0]
        vertices = self.positions[faces]
        normals = np.cross(vertices[:, 1] - vertices[:, 0], vertices[:, 2] - vertices[:, 0])
        self.assertTrue(np.all(normals[:, 2] > 0))
        origin = self.positions[np.linalg.norm(self.positions[:, :2], axis=1) < 1e-6]
        self.assertEqual(len(origin), 1)
        self.assertAlmostEqual(origin[0, 2], 0.0, places=6)

    def test_visual_and_collision_share_bounded_mesh(self):
        world = ET.parse(self.directory / "terrain.world")
        self.assertFalse(world.findall(".//heightmap"))
        collision = world.find(".//collision/geometry/mesh/uri").text
        visual = world.find(".//visual/geometry/mesh/uri").text
        self.assertEqual(collision, visual)
        self.assertTrue(collision.endswith("/davosdorf_terrain.dae"))

    def test_regeneration_replaces_previous_terrain(self):
        command = self.command.copy()
        command[command.index("--world-template") + 1] = str(self.directory / "terrain.world")
        subprocess.run(command, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        world = ET.parse(self.directory / "terrain.world")
        self.assertEqual(len(world.findall('.//model[@name="davosdorf_terrain"]')), 1)

    def test_visual_preserves_satellite_texture_material(self):
        world = ET.parse(self.directory / "terrain.world")
        self.assertIsNone(world.find(".//visual/material"), "SDF colors must not override the textured mesh")
        image = self.mesh.find(".//c:library_images/c:image/c:init_from", self.ns)
        self.assertEqual(image.text, "davosdorf_orthophoto.png")
        texture = self.mesh.find(".//c:lambert/c:diffuse/c:texture", self.ns)
        self.assertIsNotNone(texture)


if __name__ == "__main__":
    unittest.main()
