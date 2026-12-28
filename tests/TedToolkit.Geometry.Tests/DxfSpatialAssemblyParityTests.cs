// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays io/src/dxf3d.rs and engine/src/cmd/sketch_3d.rs::insert_entities_3d.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class DxfSpatialAssemblyParityTests
{
    [Test]
    public async Task Should_apply_the_units_to_the_world_geometry_after_arc_admission()
    {
        const string header = "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n1\n0\nENDSEC\n";
        var drawing = DxfSpatialAssembly.Read(header + Drawing(
            "0\nLINE\n11\n1\n31\n1\n0\nPOINT\n10\n3\n20\n4\n30\n5\n" +
            "0\nLWPOLYLINE\n8\nprofile\n38\n5\n230\n-1\n10\n1\n20\n2\n10\n3\n20\n2\n" +
            "0\nCIRCLE\n40\n5e-10\n"));
        await Assert.That(drawing.Entities.Length).IsEqualTo(5);
        await Near(drawing.Entities[0].Stations[1], new(25.4, 0, 25.4));
        await Near(drawing.Entities[1].Stations.Single(), new(76.2, 101.6, 127));
        await Near(drawing.Entities[2].Stations[0], new(-25.4, 50.8, -127));
        await Near(drawing.Entities[2].Stations[1], new(-76.2, 50.8, -127));
        // A radius below the file-space admission threshold fails arc admission before the inch-to-mm conversion.
        await Assert.That(drawing.Entities[3].IsArc).IsFalse();
        await Assert.That(drawing.Entities[4].IsArc).IsFalse();
        await Assert.That(drawing.SpansZ(254)).IsFalse();
        await Assert.That(drawing.SpansZ(253)).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_closing_bulge_and_split_the_straight_run_at_each_curved_piece()
    {
        var drawing = DxfSpatialAssembly.Read(Drawing(
            "0\nLWPOLYLINE\n8\ncut\n70\n1\n38\n7\n" +
            "10\n0\n20\n0\n42\n1\n10\n2\n20\n0\n10\n2\n20\n0\n" +
            "10\n2\n20\n2\n10\n0\n20\n2\n42\n-1\n" +
            "0\nLWPOLYLINE\n10\n0\n20\n0\n42\n1e-15\n10\n2\n20\n0\n"));
        var entities = drawing.Entities;
        await Assert.That(entities.Length).IsEqualTo(4);
        await Assert.That(entities[0].IsArc && entities[2].IsArc).IsTrue();
        await Near(entities[0].Stations[1], new(1, -1, 7));
        await Near(entities[2].Stations[1], new(1, 1, 7));
        await Assert.That(entities[1].IsArc).IsFalse();
        await Assert.That(entities[1].Stations.Length).IsEqualTo(3);
        await Assert.That(entities[1].Stations[0]).IsEqualTo(entities[0].Stations[^1]);
        await Assert.That(entities[1].Stations[^1]).IsEqualTo(entities[2].Stations[0]);
        await Assert.That(entities[2].Stations[^1]).IsEqualTo(entities[0].Stations[0]);
        await Assert.That(entities[3].IsArc).IsFalse();
        await Assert.That(entities[3].Stations.Length).IsEqualTo(2);
        await Assert.That(drawing.GetWires().Count()).IsEqualTo(5);
    }

    [Test]
    public async Task Should_read_spatial_vertices_in_world_coordinates_and_ignore_meshes_and_frame_controls()
    {
        var drawing = DxfSpatialAssembly.Read(Drawing(
            "0\nPOLYLINE\n70\n9\n8\nL1\n230\n-1\n" +
            "0\nVERTEX\n10\n0\n30\n5\n70\n32\n42\n1\n" +
            "0\nVERTEX\n10\n5\n70\n16\n0\nVERTEX\n10\n4\n70\n128\n" +
            "0\nVERTEX\n10\n10\n30\n-5\n70\n32\n0\nVERTEX\n10\n10\n20\n3\n0\nSEQEND\n" +
            "0\nPOLYLINE\n70\n16\n0\nVERTEX\n10\n0\n0\nVERTEX\n10\n1\n0\nSEQEND\n" +
            "0\nPOLYLINE\n70\n64\n0\nVERTEX\n10\n0\n0\nVERTEX\n10\n2\n0\nSEQEND\n"));
        var chain = drawing.Entities.Single();
        await Assert.That(chain.Layer).IsEqualTo("L1");
        await Assert.That(chain.IsArc).IsFalse();
        await Assert.That(chain.Stations.Length).IsEqualTo(4);
        await Assert.That(chain.Stations[0]).IsEqualTo(new Point3d(0, 0, 5));
        await Assert.That(chain.Stations[1]).IsEqualTo(new Point3d(10, 0, -5));
        await Assert.That(chain.Stations[^1]).IsEqualTo(chain.Stations[0]);
        await Assert.That(drawing.GetWires().Count()).IsEqualTo(3);
        await Assert.That(drawing.Skipped.Count).IsEqualTo(0);
    }

    [Test]
    public async Task Should_snap_a_closed_straight_run_before_scaling_and_keep_an_object_space_heavy_bulge()
    {
        var drawing = DxfSpatialAssembly.Read("9\n$INSUNITS\n70\n6\n" + Drawing(
            "0\nLWPOLYLINE\n70\n1\n10\n0\n20\n0\n10\n1\n20\n0\n10\n1\n20\n1\n10\n0\n20\n5e-13\n" +
            "0\nPOLYLINE\n230\n-1\n0\nVERTEX\n10\n0\n30\n5\n42\n1\n0\nVERTEX\n10\n2\n30\n5\n0\nSEQEND\n"));
        var loop = drawing.Entities[0].Stations;
        await Assert.That(loop.Length).IsEqualTo(4);
        await Assert.That(loop[0]).IsEqualTo(loop[^1]);
        await Assert.That(drawing.Entities[1].IsArc).IsTrue();
        await Near(drawing.Entities[1].Stations[1], new(-1000, -1000, -5000));
    }

    [Test]
    public async Task Should_use_sector_extrema_for_bounds_and_keep_z_when_placing_sideways_arcs()
    {
        var drawing = DxfSpatialAssembly.Read(Drawing(
            "0\nARC\n40\n10\n50\n0\n51\n270\n0\nCIRCLE\n210\n1\n30\n5\n40\n3\n"));
        var bounds = drawing.GetXYBounds();
        await Assert.That(bounds.Width).IsEqualTo(20d).Within(1e-9);
        await Assert.That(bounds.Height).IsEqualTo(20d).Within(1e-9);
        await Assert.That(drawing.SpansZ(5.9)).IsTrue();
        await Assert.That(drawing.Entities.Length).IsEqualTo(3);
        await Assert.That(drawing.Entities.All(entity => entity.IsArc)).IsTrue();
        var placed = drawing.Place(new(5, 0), 2, Math.PI / 2, new(1, 2));
        await Near(placed.Entities[1].Stations[0], new(-5, 2, 0));
        await Near(placed.Entities[1].Stations[1], new(1, 2, 6));
        await Near(placed.Entities[1].Stations[^1], placed.Entities[2].Stations[0]);
        await Near(placed.Entities[2].Stations[^1], placed.Entities[1].Stations[0]);
        await Near(drawing.Entities[1].Stations[1], new(5, 0, 3));
    }

    [Test]
    public async Task Should_preserve_read_order_and_insert_the_chords_before_arcs_per_sketch()
    {
        var drawing = DxfSpatialAssembly.Read("0\nSECTION\n2\nBLOCKS\n0\nTEXT\n0\nENDSEC\n" + Drawing(
            "0\nARC\n8\nA\n40\n2\n50\n270\n51\n90\n30\n5\n" +
            "0\nPOINT\n8\nB\n10\n2\n0\nLINE\n8\nA\n11\n3\n0\nCIRCLE\n8\nA\n40\n1\n" +
            "0\nLINE\n11\n1e-12\n0\nTEXT\n0\nINSERT\n0\nTEXT\n0\nSPLINE\n0\nPOINT\n10\nNaN\n"));
        await Assert.That(string.Join(",", drawing.Layers)).IsEqualTo("A,B");
        await Assert.That(drawing.Entities.Length).IsEqualTo(5);
        await Assert.That(drawing.Entities[0].IsArc).IsTrue();
        await Near(drawing.Entities[0].Stations[1], new(2, 0, 5));
        await Assert.That(string.Join(",", drawing.Skipped.Keys)).IsEqualTo("INSERT,SPLINE,TEXT");
        await Assert.That(drawing.Skipped["TEXT"]).IsEqualTo(2);
        var combined = drawing.GetWires().ToArray();
        await Assert.That(combined[0].Stations.Length).IsEqualTo(1);
        await Assert.That(combined[1].Stations.Length).IsEqualTo(2);
        await Assert.That(combined.Skip(2).All(entity => entity.IsArc)).IsTrue();
        var layered = drawing.GetWires(byLayer: true).ToArray();
        await Assert.That(layered[0].Stations.Length).IsEqualTo(2);
        await Assert.That(layered[1]).IsEqualTo(drawing.Entities[0]);
        await Assert.That(layered[^1]).IsEqualTo(drawing.Entities[1]);
    }

    [Test]
    public async Task Should_return_an_empty_set_without_the_entities_section_and_ignore_invalid_group_codes()
    {
        var empty = DxfSpatialAssembly.Read("0\nSECTION\n2\nBLOCKS\n0\nPOINT\n0\nENDSEC\n");
        await Assert.That(empty.Entities.Length).IsEqualTo(0);
        var one = DxfSpatialAssembly.Read(Drawing("0\nPOINT\nbad\n4\n20\n2\n"));
        await Assert.That(one.Entities.Single().Stations.Single()).IsEqualTo(new Point3d(0, 2, 0));
        await Assert.That(one.SpansZ(1e-6)).IsFalse();
    }

    private static string Drawing(string body) => "0\nSECTION\n2\nENTITIES\n" + body + "0\nENDSEC\n0\nEOF\n";

    private static async Task Near(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-9);
}
