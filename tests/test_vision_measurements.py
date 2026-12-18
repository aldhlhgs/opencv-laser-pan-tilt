import unittest

import cv2
import numpy as np

from vision_shapes import detect_shapes_and_laser


class TabletopMeasurementTests(unittest.TestCase):
    yellow_range = ((19, 60, 60), (48, 255, 255))

    def test_large_red_halo_needs_a_single_compact_white_core(self):
        frame = np.full((160, 190, 3), 12, np.uint8)
        cv2.ellipse(frame, (90, 80), (35, 31), 0, 0, 360, (20, 15, 208), -1)
        def spot():
            return detect_shapes_and_laser(frame, self.yellow_range)[1]
        self.assertIsNone(spot())
        cv2.circle(frame, (95, 83), 7, (246, 245, 255), -1)
        cv2.circle(frame, (150, 80), 4, (0, 0, 255), -1)
        self.assertIsNotNone(spot())
        np.testing.assert_allclose(spot()["px"], (95, 83), atol=1)
        cv2.circle(frame, (150, 80), 5, (12, 12, 12), -1)
        cv2.circle(frame, (75, 69), 6, (248, 248, 255), -1)
        self.assertIsNone(spot())

    def test_warm_yellow_square_with_laser_off(self):
        frame = np.full((100, 220, 3), 16, dtype=np.uint8)
        cv2.rectangle(frame, (90, 30), (120, 60), (15, 195, 247), -1)
        shapes, laser, _ = detect_shapes_and_laser(frame, self.yellow_range)
        self.assertIsNone(laser)
        self.assertEqual([item["shape"] for item in shapes], ["Square"])
        np.testing.assert_allclose(shapes[0]["center_px"], (105, 45), atol=0.5)

    def test_reflected_second_core_does_not_create_a_midpoint(self):
        frame = np.full((100, 160, 3), 12, np.uint8)
        cv2.ellipse(frame, (78, 54), (20, 12), 0, 0, 360, (28, 25, 230), -1)
        for point in [(69, 54), (87, 54)]:
            cv2.circle(frame, point, 4, (250, 248, 255), -1)
        self.assertIsNone(detect_shapes_and_laser(frame, self.yellow_range)[1])

    def test_two_separate_white_cored_spots_are_ambiguous_inside_search_window(self):
        frame = np.full((120, 240, 3), 10, np.uint8)
        for point in [(52, 58), (158, 60)]:
            cv2.circle(frame, point, 11, (20, 20, 220), -1)
            cv2.circle(frame, point, 4, (250, 248, 255), -1)
        self.assertIsNone(detect_shapes_and_laser(frame, self.yellow_range)[1])
        _, spot, _ = detect_shapes_and_laser(
            frame, self.yellow_range, expected_laser_px=(53, 55), search_radius_px=40)
        np.testing.assert_allclose(spot["px"], (52, 58), atol=0.5)

    def test_off_center_red_spot_without_white_core(self):
        frame = np.full((180, 270, 3), 10, np.uint8)
        cv2.circle(frame, (146, 78), 5, (28, 28, 240), -1)
        quad = np.float32([(45, 20), (220, 30), (210, 155), (50, 155)])
        _, spot, _ = detect_shapes_and_laser(frame, self.yellow_range, quad=quad,
                                             expected_laser_px=(142, 77))
        np.testing.assert_allclose(spot["px"], (146, 78), atol=0.5)

    def test_spot_outside_requested_search_area_is_missing(self):
        frame = np.full((140, 160, 3), 16, dtype=np.uint8)
        cv2.circle(frame, (125, 80), 5, (55, 55, 242), -1)
        _, laser, _ = detect_shapes_and_laser(
            frame, self.yellow_range, expected_laser_px=(35, 65), search_radius_px=20
        )
        self.assertIsNone(laser)

    def test_surface_and_white_core_are_distinct_measurements(self):
        frame = np.full((100, 220, 3), 16, dtype=np.uint8)
        cv2.rectangle(frame, (90, 30), (120, 60), (15, 195, 247), -1)
        cv2.circle(frame, (111, 39), 4, (45, 40, 245), -1)
        cv2.circle(frame, (111, 39), 2, (240, 240, 255), -1)
        shapes, laser, _ = detect_shapes_and_laser(frame, self.yellow_range)
        self.assertEqual([item["shape"] for item in shapes], ["Square"])
        np.testing.assert_allclose(shapes[0]["center_px"], (105, 45), atol=0.7)
        np.testing.assert_allclose(laser["px"], (111, 39), atol=1)

    def test_huge_high_exposure_bloom_on_yellow_beats_faint_lens_flare(self):
        frame = np.full((420, 420, 3), 18, dtype=np.uint8)
        # Simulate dim-room auto-exposure red bloom (~28,000 px^2 > old 12,000 cap) around a crisp white core
        cv2.circle(frame, (200, 160), 95, (25, 18, 215), -1)
        cv2.circle(frame, (200, 160), 9, (252, 248, 255), -1)
        # Faint secondary lens-flare reflection 140 px away (no white core)
        cv2.circle(frame, (170, 300), 3, (35, 30, 188), -1)
        _, laser, _ = detect_shapes_and_laser(frame, self.yellow_range)
        self.assertIsNotNone(laser)
        np.testing.assert_allclose(laser["px"], (200, 160), atol=1.0)

    def test_multicolor_and_white_shapes_reject_laser_and_diffuse_glare(self):
        frame = np.full((520, 760, 3), 24, dtype=np.uint8)
        multi_range = ((16, 70, 80), (158, 255, 255))
        # 6 non-red colored shapes (orange, yellow, green, cyan, blue, purple) + 1 crisp white square
        cv2.circle(frame, (90, 80), 28, (25, 145, 240), -1)               # Orange Circle
        cv2.rectangle(frame, (175, 52), (231, 108), (25, 225, 248), -1)   # Yellow Square
        cv2.circle(frame, (315, 80), 28, (55, 175, 45), -1)               # Green Circle
        cv2.rectangle(frame, (395, 52), (451, 108), (210, 200, 35), -1)   # Cyan Square
        cv2.circle(frame, (110, 280), 28, (205, 115, 35), -1)             # Blue Circle
        cv2.rectangle(frame, (210, 252), (266, 308), (195, 55, 165), -1)  # Purple Square
        cv2.rectangle(frame, (330, 252), (386, 308), (218, 220, 218), -1) # Crisp Matte White Square
        # Soft diffuse lamp glare on black paper (smooth Gaussian sheen, must be rejected!)
        yy, xx = np.ogrid[:520, :760]
        glare = (165.0 * np.exp(-(((xx - 500) ** 2) / (2 * 52 ** 2) + ((yy - 280) ** 2) / (2 * 40 ** 2)))).astype(np.uint8)
        for ch in range(3):
            frame[:, :, ch] = np.clip(frame[:, :, ch].astype(np.int16) + glare, 0, 255).astype(np.uint8)
        # Active red laser + bloom + secondary red reflection (all must be ignored as shapes!)
        cv2.circle(frame, (640, 360), 22, (25, 20, 225), -1)
        cv2.circle(frame, (640, 360), 5, (248, 248, 255), -1)
        cv2.circle(frame, (640, 140), 12, (35, 25, 185), -1)
        shapes, laser, _ = detect_shapes_and_laser(frame, multi_range)
        self.assertIsNotNone(laser)
        np.testing.assert_allclose(laser["px"], (640, 360), atol=1.0)
        self.assertEqual(len(shapes), 7)
        self.assertEqual(sum(1 for s in shapes if s["shape"] == "Square"), 4)
        self.assertEqual(sum(1 for s in shapes if s["shape"] == "Circle"), 3)

    def test_laser_core_isolated_on_pink_lit_white_paper_triangle(self):
        frame = np.full((240, 240, 3), 20, dtype=np.uint8)
        # Pink scatter halo around a white triangle hit by red laser
        cv2.circle(frame, (120, 120), 42, (60, 35, 225), -1)
        # Pink-lit white paper patches that exceed (170,140,246) but stay below (225,220,250)
        for pt in [(100, 105), (138, 108), (112, 138)]:
            cv2.circle(frame, pt, 7, (198, 174, 253), -1)
        # Single blazing pure-white laser core (255, 253, 255)
        cv2.circle(frame, (124, 126), 5, (255, 253, 255), -1)
        _, laser, _ = detect_shapes_and_laser(frame, ((16, 70, 80), (158, 255, 255)))
        self.assertIsNotNone(laser)
        np.testing.assert_allclose(laser["px"], (124, 126), atol=1.0)

    def test_uneven_classroom_lighting_pale_colors_and_mint_laser_core(self):
        # Simulate harsh classroom overhead lighting: black paper varies from V=45 (left) to V=135 (right)!
        h, w = 520, 760
        yy, xx = np.mgrid[0:h, 0:w]
        bg_val = (45.0 + 85.0 * (xx / float(w))).astype(np.float32)
        frame = np.stack([bg_val + 8.0, bg_val, bg_val], axis=2).clip(0, 255).astype(np.uint8)
        # Pale washed-out mint green circle (low S under bright LED), dark blue square in shadow, white square in bright zone
        cv2.circle(frame, (520, 120), 26, (195, 225, 160), -1)            # Washed-out mint circle on bright side
        cv2.rectangle(frame, (90, 95), (146, 151), (130, 82, 58), -1)     # Dark blue square on dim side (V<135, low contrast!)
        cv2.rectangle(frame, (540, 310), (596, 366), (220, 222, 220), -1) # White square on bright side
        # Bloated pink-lit mint square (767px core at 170,140,246) with a compact 12px blazing core at (268, 342)
        cv2.rectangle(frame, (235, 310), (295, 370), (200, 195, 250), -1)
        cv2.circle(frame, (268, 342), 20, (192, 180, 248), -1)
        cv2.circle(frame, (268, 342), 5, (255, 255, 255), -1)
        shapes, laser, _ = detect_shapes_and_laser(frame, ((16, 70, 80), (158, 255, 255)))
        self.assertIsNotNone(laser)
        np.testing.assert_allclose(laser["px"], (268, 342), atol=1.5)
        # All 3 untouched shapes (mint circle, dark blue square, white square) cleanly detected without glare false positives
        self.assertGreaterEqual(len(shapes), 3)
        self.assertEqual(sum(1 for s in shapes if s["shape"] == "Circle"), 1)
        self.assertGreaterEqual(sum(1 for s in shapes if s["shape"] == "Square"), 2)

    def test_c_shaped_outer_halo_with_nested_inner_core_on_yellow_triangle(self):
        # Reproduce classroom failure: red halo wraps outside yellow triangle (C-shaped with tiny gap)
        # while a small detached core sits inside the yellow triangle -> same single laser spot!
        frame = np.full((260, 260, 3), 95, dtype=np.uint8)
        # Outer red halo around yellow triangle
        cv2.circle(frame, (130, 130), 50, (35, 30, 225), -1)
        # Yellow triangle covering interior & touching one side so outer red ring opens into a C-shape
        tri = np.array([[130, 76], [86, 162], [176, 158]], np.int32)
        cv2.fillConvexPoly(frame, tri, (30, 238, 248))
        # Detached tiny inner red lip + white core right at center of yellow triangle
        cv2.circle(frame, (130, 132), 11, (35, 35, 235), -1)
        cv2.circle(frame, (130, 132), 5, (252, 250, 255), -1)
        _, laser, _ = detect_shapes_and_laser(frame, ((16, 70, 80), (158, 255, 255)))
        self.assertIsNotNone(laser)
        np.testing.assert_allclose(laser["px"], (130, 132), atol=2.0)

    def test_detached_white_core_inside_yellow_circle_with_outer_crescent_halo(self):
        # Reproduce 09:14:20 failure: white core inside yellow circle has low local red_excess (~20-45)
        # while strong red halo (red_excess ~170) sits 15px outside on the black paper, plus bright tan desk edge!
        frame = np.full((280, 320, 3), 95, dtype=np.uint8)
        # Bright tan wooden desk strip on right edge (red_excess ~35, must be ignored!)
        frame[:, 300:] = (170, 208, 242)
        # Crescent red halo below-left of yellow circle
        cv2.circle(frame, (125, 152), 40, (30, 25, 225), -1)
        # Solid yellow circle separating core from outer red halo
        cv2.circle(frame, (140, 130), 34, (30, 238, 250), -1)
        # White laser core inside lower yellow circle (no red ring touching it directly!)
        cv2.circle(frame, (134, 150), 5, (235, 238, 254), -1)
        _, laser, _ = detect_shapes_and_laser(frame, ((16, 70, 80), (158, 255, 255)))
        self.assertIsNotNone(laser)
        np.testing.assert_allclose(laser["px"], (134, 150), atol=1.5)

    def test_laser_on_and_near_bright_classroom_yellow_square_with_wire_glare(self):
        # Reproduce 09:22:33 classroom failure:
        # 1) Unlit glaring yellow square reaches (225, 255, 255) (G-B=30) + warm corner (181, 247, 255)
        # 2) Red servo wire glare at corner has ex_max=62, core170>5 but hot225=0
        # 3) Laser dead center of a 100x100 yellow square sits 52px from outer red halo on black paper
        frame = np.full((340, 420, 3), 96, dtype=np.uint8)
        # Bottom-left red servo wire glare (must never create competing core!)
        cv2.rectangle(frame, (12, 290), (26, 326), (35, 30, 145), -1)
        cv2.rectangle(frame, (15, 298), (23, 314), (200, 211, 255), -1)
        # Nearby bright unlit yellow square under ceiling LED (maxBGR=(225,255,255), G-B=30)
        cv2.rectangle(frame, (265, 95), (350, 180), (225, 255, 255), -1)
        # Large 100x100 yellow square with outer red halo on black paper 52px from center
        cv2.circle(frame, (145, 165), 68, (35, 30, 185), -1)
        cv2.rectangle(frame, (95, 115), (195, 215), (185, 250, 255), -1)
        # Pure-white laser core dead center of the 100x100 yellow square
        cv2.circle(frame, (145, 165), 5, (252, 250, 255), -1)
        _, laser, _ = detect_shapes_and_laser(frame, ((16, 70, 80), (158, 255, 255)))
        self.assertIsNotNone(laser)
        np.testing.assert_allclose(laser["px"], (145, 165), atol=1.5)

        # Also test laser on black paper 20px outside the glaring (225,255,255) yellow square
        frame2 = np.full((340, 420, 3), 96, dtype=np.uint8)
        cv2.rectangle(frame2, (240, 110), (325, 195), (225, 255, 255), -1)
        cv2.circle(frame2, (218, 152), 28, (35, 30, 215), -1)
        cv2.rectangle(frame2, (240, 110), (325, 195), (225, 255, 255), -1)
        cv2.circle(frame2, (218, 152), 5, (252, 250, 255), -1)
        _, laser2, _ = detect_shapes_and_laser(frame2, ((16, 70, 80), (158, 255, 255)))
        self.assertIsNotNone(laser2)
        np.testing.assert_allclose(laser2["px"], (218, 152), atol=1.5)


if __name__ == "__main__":
    unittest.main()
