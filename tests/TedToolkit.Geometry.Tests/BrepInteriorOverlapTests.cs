// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regression cases in query/planar_disjoint.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepInteriorOverlapTests
{
    [Test]
    [Arguments("far")]
    [Arguments("gap")]
    [Arguments("flush")]
    [Arguments("overlap")]
    [Arguments("slab")]
    [Arguments("same")]
    [Arguments("nested")]
    [Arguments("corner")]
    [Arguments("crossing-bars")]
    [Arguments("hollow-overlap")]
    [Arguments("hollow-free")]
    [Arguments("slot-flush")]
    [Arguments("slot-overlap")]
    [Arguments("slot-fine")]
    [Arguments("slot-subzone")]
    [Arguments("window-flush")]
    [Arguments("window-overlap")]
    [Arguments("drilled-flush")]
    [Arguments("drilled-slab")]
    [Arguments("matching-pin")]
    [Arguments("oversized-pin")]
    [Arguments("eccentric-pin")]
    [Arguments("tangent-pin")]
    [Arguments("biting-pin")]
    [Arguments("curved-undetermined")]
    public async Task Should_match_the_pinned_interior_relationship_in_both_orders(string key)
    {
        var (a, b) = Pair(key);
        var expected = await Native(key);
        var first = a.ClassifyInteriorOverlap(b);
        await Assert.That(Code(first)).IsEqualTo(expected[0]).Because($"{key}, forward");
        var second = BrepOperations.ClassifyInteriorOverlap(BrepConverter.ToRecord(b), BrepConverter.ToRecord(a));
        await Assert.That(Code(second)).IsEqualTo(expected[1]).Because($"{key}, reverse through Record");
    }

    [Test]
    public async Task Should_keep_boundary_contact_distinct_from_overlap_through_ops()
    {
        var (a, b) = Pair("flush");
        var first = BrepConverter.ToRecord(a);
        var second = BrepConverter.ToRecord(b);
        await Assert.That(BrepOperations.Meets(first, second, 1e-7)).IsTrue();
        var answer = BrepOperations.ClassifyInteriorOverlap(first, second);
        await Assert.That(Code(answer)).IsEqualTo((await Native("ops-flush"))[0]);
        await Assert.That(answer).IsEqualTo(BrepInteriorOverlap.Disjoint);
    }

    [Test]
    public async Task Should_refuse_to_certify_a_sheet_and_honor_cancellation()
    {
        var extent = Box(default, 10, 10, 10);
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 2);
        await Assert.That(extent.ClassifyInteriorOverlap(sheet)).IsEqualTo(BrepInteriorOverlap.Undetermined);
        await Assert.That(sheet.ClassifyInteriorOverlap(extent)).IsEqualTo(BrepInteriorOverlap.Undetermined);
        await Assert.That(() => extent.ClassifyInteriorOverlap(extent, new CancellationToken(true))).Throws<OperationCanceledException>();
    }

    private static (Brep First, Brep Second) Pair(string key) => key switch
    {
        "far" => (Stock(), Box(new(20, 0, 0), 10, 10, 10)),
        "gap" => (Stock(), Box(new(10.00003, 0, .00003), 10, 10, 10)),
        "flush" => (Stock(), Box(new(10, 0, .00003), 10, 10, 10)),
        "overlap" => (Stock(), Box(new(9.9, 0, 0), 10, 10, 10)),
        "slab" => (Stock(), Box(new(10 - 5e-7, 0, 0), 10, 10, 10)),
        "same" => (Stock(), Stock()),
        "nested" => (Stock(), Box(new(2, 2, 2), 2, 2, 2)),
        "corner" => (Stock(), Box(new(10, 10, 10), 10, 10, 10)),
        "crossing-bars" => (Box(new(-10, -2, 0), 20, 4, 5), Box(new(-2, -10, -1), 4, 20, 7)),
        "hollow-overlap" => (Hollow(4, 2), Hollow(3, 1)),
        "hollow-free" => (Hollow(4, 2), Box(new(-.5, -.5, -.5), 1, 1, 1)),
        "slot-flush" => Tenon(0, large: false),
        "slot-overlap" => Tenon(.5, large: false),
        "slot-fine" => Tenon(3e-5, large: false),
        "slot-subzone" => Tenon(5e-6, large: false),
        "window-flush" => Tenon(0, large: true),
        "window-overlap" => Tenon(.05, large: true),
        "drilled-flush" => (Drilled(0, 10), TurnOver(Drilled(10, 5))),
        "drilled-slab" => (Drilled(0, 10), Drilled(10 - 5e-7, 5)),
        "matching-pin" => (Drilled(0, 10, extra: true), Cylinder(0, 0, -5, 3, 20)),
        "oversized-pin" => (Drilled(0, 10, extra: true), Cylinder(0, 0, -5, 3.01, 20)),
        "eccentric-pin" => (Drilled(0, 10, extra: true), Cylinder(5e-4, 0, -5, 3, 20)),
        "tangent-pin" => (Side(), Cylinder(13, 0, -2, 3, 14)),
        "biting-pin" => (Side(), Cylinder(13 - 1e-4, 0, -2, 3, 14)),
        "curved-undetermined" => (Stock(), Cylinder(0, 5, 0, 2, 10)),
        _ => throw new ArgumentException("The fixture is not recognized.", nameof(key)),
    };

    private static (Brep, Brep) Tenon(double depth, bool large)
    {
        var width = large ? 18 : 10;
        var height = large ? 12 : 10;
        var scale = large ? 100 : 50;
        var extent = large ? -40 : -20;
        var plate = Difference(Box(new(extent, extent, 0), scale, scale, height), Box(new(0, 0, -2), width, width, height + 4));
        if (large)
            foreach (var x in new[] { -20, 38 })
                plate = Difference(plate, Cylinder(x, 9, -2, 3, 16));
        return (plate, Box(new(-depth, 0, depth == 0 ? 3e-5 : 0), width, width, height));
    }

    private static Brep Drilled(double z, double height, bool extra = false)
    {
        var body = Difference(Box(new(-20, -20, z), 40, 40, height), Cylinder(0, 0, z - 2, 3, height + 4));
        return extra ? Difference(body, Cylinder(12, 0, z - 2, 2, height + 4)) : body;
    }

    private static Brep TurnOver(Brep body)
    {
        var (s, c) = Math.SinCos(Math.PI);
        return body.Transform(new(default, new(c, s, 0), new(-s, c, 0)));
    }

    private static Brep Hollow(double outer, double inner) => Difference(
        Box(new(-outer, -outer, -outer), 2 * outer, 2 * outer, 2 * outer),
        Box(new(-inner, -inner, -inner), 2 * inner, 2 * inner, 2 * inner));

    private static Brep Difference(Brep first, Brep tool) => Brep.Boolean(first, tool, BrepBooleanOperation.Difference);

    private static Brep Side() => Box(new(0, -20, 0), 10, 40, 10);

    private static Brep Stock() => Box(default, 10, 10, 10);

    private static Brep Box(Point3d origin, double x, double y, double z) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin.OffsetFrom(default)), x, y, z);

    private static Brep Cylinder(double x, double y, double z, double radius, double height) =>
        BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(x, y, z)), radius, height);

    private static double Code(BrepInteriorOverlap answer) => answer switch
    {
        BrepInteriorOverlap.Disjoint => 1,
        BrepInteriorOverlap.Overlaps => 0,
        _ => -1,
    };

    private static async Task<double[]> Native(string key) =>
        (await SolidCoreReference.ReadObservations("interior_overlap", "TEDTOOLKIT_INTERIOR_OVERLAP_REFERENCE"))[key];
}
