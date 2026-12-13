// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the pocket_and_hole stock in SolidCore's tests/round_end_past_side_edge.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TangentPocketCylinderBooleanTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_cut_the_cylinder_at_the_pocket_lip_without_changing_its_material_boundary(bool oppositeSeam)
    {
        var (pocket, cutter) = ReadOperands(oppositeSeam);
        var stockBefore = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(pocket));
        var cutterBefore = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(cutter));
        var result = Brep.Boolean(pocket, cutter, BrepBooleanOperation.Difference);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(pocket))).IsEqualTo(stockBefore);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(cutter))).IsEqualTo(cutterBefore);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(result))) ??
            throw new InvalidOperationException("The Boolean result must survive strict record exchange.");
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var read = BrepConverter.ToKernel(portable, validateTopology: true);
        var checks = read.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(checks.IsValid).IsTrue().Because(string.Join(" | ", checks.Findings));
        await Assert.That(read.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(read.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(read.GetVolume(1e-9)).IsEqualTo(7_680 - 16 * Math.PI).Within(1e-7);
        await CheckMaterial(new(19.5, 1, 4), expected: true);
        await CheckMaterial(new(22, 1, 4), expected: false);
        await CheckMaterial(new(22, 3, 4), expected: true);
        await CheckMaterial(new(22, 1, 9), expected: false);
        await CheckMaterial(new(19.5, 1, 9), expected: true);

        var floor = new List<BrepEdgeId>();
        var lip = new List<BrepEdgeId>();
        for (var i = 0; i < read.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = read.GetEdge(id);
            if (edge.CurveLabel is not Circle3d circle || Math.Abs(circle.Radius - 2) > 1e-10)
                continue;
            if (Math.Abs(circle.Center.Z) <= 1e-10)
                floor.Add(id);
            else if (Math.Abs(circle.Center.Z - 8) <= 1e-10)
                lip.Add(id);
        }
        await Assert.That(floor.Count).IsGreaterThan(0);
        await Assert.That(lip.Count).IsGreaterThan(0);
        foreach (var id in floor.Concat(lip))
        {
            await Assert.That(read.GetRadialEdgeUses(id).Length).IsEqualTo(2);
            await Assert.That(read.TryBoundEdgeTrimGap(id, 2 * read.Tolerance, out var gap) && gap <= 2 * read.Tolerance).IsTrue();
        }

        async Task CheckMaterial(Point3d point, bool expected)
        {
            var location = read.ClassifyPoint(point, includeBoundary: false);
            await Assert.That(location.Location).IsEqualTo(BrepPointLocation.Region);
            await Assert.That(location.Region is { } region && !read.GetRegion(region).IsVoid).IsEqualTo(expected);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_slit_endpoint_displacement_or_a_mismatched_lift(bool moveEndpoint)
    {
        var (pocket, cutter) = ReadOperands(oppositeSeam: false);
        const double tolerance = 1e-5;
        var intersections = ProtoTopologyManager.IntersectBodyFaces(pocket, cutter, tolerance, applyBooleanStripRules: true);
        await Assert.That(intersections.Edges.Length).IsEqualTo(5);
        var imprint = intersections.Topology.ImprintFaceSections(intersections.Second, intersections.Edges.AsSpan()[..^1]);
        var proto = intersections.Topology.GetEdge(intersections.Edges[^1]);
        var definition = proto.Definition ?? throw new InvalidOperationException("The pocket lip must have two authored trims.");
        if (definition.Sources?.Second.Witness.Face is not { } original || definition.SecondTrim is not ICurve3d trim ||
            definition.Conic is not { } conic || proto.Curve is not BSplineCurve carrier)
            throw new InvalidOperationException("The held cutter needs the circular lip and its cylindrical trim.");

        var body = imprint.Body;
        var matchingFace = imprint.FaceDescendants[original].Single(face =>
        {
            var uv = trim.Evaluate(proto.Interval.Midpoint);
            return body.ClassifyFaceUv(face, new(uv.X, uv.Y), tolerance).Location == BrepFacePointLocation.Interior;
        });
        var start = FindVertex(body, carrier.Evaluate(proto.Interval.Min));
        var end = FindVertex(body, carrier.Evaluate(proto.Interval.Max, SplineKnotSide.Left));
        var spatial = new BrepEdge(carrier, proto.Interval, start, end) { Tolerance = definition.Tolerance, CurveLabel = conic.ReadLabel(carrier) };
        var exact = BrepCurveGeometry.ToBoundedSpline(trim, proto.Interval, definition.Tolerance);
        var control = moveEndpoint ? exact.ControlPoints.Length - 1 : exact.ControlPoints.Length / 2;
        var point = exact.ControlPoints[control];
        var invalid = exact.WithControlPoint(control, new(point.X, point.Y + (moveEndpoint ? 1e-11 : .01), 0));
        Action insert = () => body.InsertFaceSection(matchingFace, spatial, invalid, tolerance, default, fitSectionEndpoints: true);
        await Assert.That(insert).Throws<NotSupportedException>();
    }

    private static (Brep Pocket, Brep Cutter) ReadOperands(bool oppositeSeam)
    {
        var frame = Frame3d.Identity;
        var block = BrepPrimitives.CreateBox(frame, 40, 20, 10);
        var pocket = BrepPrimitives.CreateBox(frame.Translate(new(20, -1, 8)), 21, 9, 3);
        var sign = oppositeSeam ? -1d : 1d;
        if (!Frame3d.TryCreateOrthonormal(new(22, 0, -5), new(sign, 0, 0), new(0, sign, 0), out var cylinder))
            throw new InvalidOperationException("The cutter requires a vertical cylinder frame.");
        return (Brep.Boolean(block, pocket, BrepBooleanOperation.Difference), BrepPrimitives.CreateCylinder(cylinder, 2, 20));
    }

    private static BrepVertexId FindVertex(Brep body, Point3d point) => Enumerable.Range(0, body.Vertices.Length)
        .Select(index => new BrepVertexId(index)).Single(id => body.GetVertex(id).Point.OffsetFrom(point).Length <= 1e-10);
}
