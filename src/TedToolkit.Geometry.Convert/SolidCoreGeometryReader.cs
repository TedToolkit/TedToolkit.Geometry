// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/brep.rs and solidcore-convert/src/brep.rs.

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Record.SolidCoreNativeBrepFile;

namespace TedToolkit.Geometry.Convert;

internal sealed partial class SolidCoreGeometryReader
{
    private const int MaximumDepth = 16;
    private const int MaximumItems = 4_000_000;
    private int _items;
    private ulong _version;

    internal BrepRecord Read(JsonElement document, out Dictionary<int, SurfaceRecord>? nativeRayForms)
    {
        nativeRayForms = null;
        Fields(document, ["version", "tolerance", "regions", "shells", "faces", "edges", "vertices"]);
        _version = Unsigned(Member(document, "version"));
        Check(IsSupportedGeometryVersion(_version), "The native geometry schema version is invalid.");
        var rawVertices = Array(Member(document, "vertices"));
        var rawEdges = Array(Member(document, "edges"));
        var rawFaces = Array(Member(document, "faces"));
        var rawShells = Array(Member(document, "shells"));
        var rawRegions = Array(Member(document, "regions"));
        Check(rawShells.GetArrayLength() is >= 1 and <= 1024 && rawRegions.GetArrayLength() is >= 1 and <= 2049,
            "The native shell or region count is invalid.");
        Count(rawVertices.GetArrayLength() + rawEdges.GetArrayLength() + rawFaces.GetArrayLength() + rawRegions.GetArrayLength());

        var vertices = rawVertices.EnumerateArray().Select(Vertex).ToImmutableArray();
        var edges = rawEdges.EnumerateArray().Select(Edge).ToImmutableArray();
        var loops = new List<LoopRecord>();
        var faceBuilder = ImmutableArray.CreateBuilder<FaceRecord>(rawFaces.GetArrayLength());
        foreach (var value in rawFaces.EnumerateArray())
        {
            var face = Face(value, loops, edges, out var nativeRayForm);
            if (nativeRayForm is not null && face.ProceduralBlend is null)
                (nativeRayForms ??= []).Add(faceBuilder.Count, nativeRayForm);
            faceBuilder.Add(face);
        }
        var faces = faceBuilder.MoveToImmutable();
        var shells = rawShells.EnumerateArray().Select(Shell).ToImmutableArray();
        var nativeRegions = rawRegions.EnumerateArray().Select(Region).ToImmutableArray();
        var authoredBodyZone = ReadZoneTolerance(Member(document, "tolerance"));
        var bodyZone = authoredBodyZone;
        foreach (var edge in edges)
            bodyZone = Math.Min(bodyZone, edge.Tolerance);
        foreach (var vertex in vertices)
            bodyZone = Math.Min(bodyZone, vertex.Tolerance);
        ValidateNativeOrder(vertices.Length, edges, faces, loops, shells, nativeRegions);
        faces = ApplyFaceZones(faces, loops, edges, vertices, authoredBodyZone, bodyZone);
        edges = CompletePoleTrims(vertices, edges, faces, loops);
        var enclosed = new bool?[shells.Length];
        Check(!nativeRegions[0].IsVoid, "The native exterior region is marked as a void.");
        foreach (var region in nativeRegions.Skip(1))
        {
            Check(!region.Shells.IsEmpty, "A bounded region requires an outer shell.");
            var shell = region.Shells[0];
            Check(enclosed[shell] is null && !shells[shell].Faces.IsEmpty, "An outer shell must enclose one bounded region.");
            enclosed[shell] = region.IsVoid;
        }

        var regions = nativeRegions.Select((region, index) => new RegionRecord(index == 0, region.IsVoid,
            [.. region.Shells.Select((shell, position) => new ShellUseRecord(shell,
                enclosed[shell] is bool insideIsVoid && insideIsVoid == (index != 0 && position == 0)))]))
            .ToImmutableArray();
        var expanded = shells.Select((shell, index) => enclosed[index].HasValue || shell.Faces.IsEmpty ? shell :
            shell with { Faces = [.. shell.Faces, .. shell.Faces.Select(face => face with { IsReversed = !face.IsReversed })] });
        var record = new BrepRecord(BrepRecord.CurrentVersion, vertices, edges, [.. loops], faces, [.. expanded], regions)
        {
            Tolerance = bodyZone,
        };
        return record.ReanchorRadialUses();
    }

    private static ImmutableArray<FaceRecord> ApplyFaceZones(ImmutableArray<FaceRecord> faces,
        List<LoopRecord> loops, ImmutableArray<EdgeRecord> edges, ImmutableArray<VertexRecord> vertices,
        double authoredBodyZone, double bodyZone)
    {
        // Native own_tolerances uses the authored body band for faces. An incident edge or a
        // point loop can reduce it; an ordinary edge endpoint only affects the body's minimum.
        if (faces.IsEmpty || authoredBodyZone == bodyZone)
            return faces;

        var result = faces.ToBuilder();
        for (var i = 0; i < faces.Length; i++)
        {
            var faceZone = authoredBodyZone;
            foreach (var index in faces[i].Loops)
            {
                var loop = loops[index];
                if (loop.Vertex is int vertex)
                    faceZone = Math.Min(faceZone, vertices[vertex].Tolerance);
                else
                    foreach (var trim in loop.Trims)
                        faceZone = Math.Min(faceZone, edges[trim.Edge!.Value].Tolerance);
            }
            if (faceZone != bodyZone)
                result[i] = faces[i] with { Tolerance = faceZone };
        }
        return result.MoveToImmutable();
    }

    private static VertexRecord Vertex(JsonElement vertex)
    {
        Fields(vertex, ["point", "tolerance"]);
        return new(Point3(Member(vertex, "point")), null) { Tolerance = ReadZoneTolerance(Member(vertex, "tolerance")) };
    }

    private EdgeRecord Edge(JsonElement edge)
    {
        Fields(edge, ["curve", "nurbs", "interval", "vertices", "tolerance", "uses"]);
        var interval = Interval(Member(edge, "interval"));
        var curve = Curve(Member(edge, "curve"));
        CurveRecord? label = null;
        NativeEdgeCarrierKind? nativeCarrier = null;
        SegmentRecord? nativeLineBasis = null;
        if (Optional(edge, "nurbs") is { } authored)
        {
            Check(curve is SegmentRecord or CircleRecord or EllipseRecord, "The edge does not admit an authored spline form.");
            label = curve;
            curve = Curve(authored);
            Check(curve is SplineCurveRecord or HomogeneousSplineCurveRecord, "The authored edge form must be a spline.");
            if (label is CircleRecord or EllipseRecord)
                label = ReadConicEdgeLabel(curve, label);
        }
        else
        {
            Check(curve is not (CircleRecord or EllipseRecord), "A native conic edge requires an authored spline form.");
            if (curve is SegmentRecord line && interval != (0d, 1d))
            {
                var a = NativeEdgeCarrierRecord.EvaluateBasis(line, interval.Start);
                var b = NativeEdgeCarrierRecord.EvaluateBasis(line, interval.End);
                Check(a != b, "The bounded line collapses in the managed parameter range.");
                curve = new SplineCurveRecord(1, [a, b], [interval.Start, interval.Start, interval.End, interval.End], []);
                nativeCarrier = NativeEdgeCarrierKind.BareLine;
                nativeLineBasis = line;
            }
            else if (curve is SplineCurveRecord or HomogeneousSplineCurveRecord)
                nativeCarrier = NativeEdgeCarrierKind.Spline;
        }

        var vertices = Array(Member(edge, "vertices"), 2);
        var uses = Array(Member(edge, "uses"));
        Count(uses.GetArrayLength());
        var record = new EdgeRecord(curve, interval.Start, interval.End, Index(vertices[0]), Index(vertices[1]), false, null)
        {
            CurveLabel = label,
            Tolerance = ReadZoneTolerance(Member(edge, "tolerance")),
            Uses = [.. uses.EnumerateArray().Select(Radial)],
        };
        return nativeCarrier is { } kind ? record with { NativeCarrier = NativeEdgeCarrierRecord.Capture(record, kind, nativeLineBasis) } : record;

        static EdgeUseReferenceRecord Radial(JsonElement use)
        {
            Fields(use, ["face", "loop", "position", "upper"]);
            return new(Index(Member(use, "face")), Index(Member(use, "loop")), Index(Member(use, "position")), Flag(Member(use, "upper")));
        }
    }

    private static CurveRecord? ReadConicEdgeLabel(CurveRecord form, CurveRecord label)
    {
        var (authoredFrame, xRadius, yRadius) = label switch
        {
            CircleRecord circle => (new FrameRecord(circle.Center, circle.XAxis, circle.YAxis), circle.Radius, circle.Radius),
            EllipseRecord ellipse => (new FrameRecord(ellipse.Center, ellipse.XAxis, ellipse.YAxis), ellipse.XRadius, ellipse.YRadius),
            _ => throw new InvalidDataException("The native edge label must be a circle or ellipse."),
        };
        var frame = CoordinateConversion.ReadFrame(authoredFrame);
        var agreement = HomogeneousBSplineCurve.ClassifyNativeConicForm(BrepConverter.ReadCurve(form), frame, xRadius, yRadius);
        // The knot chart and edge geometry live in the authored form independently of the label.
        return agreement switch
        {
            HomogeneousBSplineCurve.ConicFormAgreement.Matched => label,
            HomogeneousBSplineCurve.ConicFormAgreement.OffConic => null,
            HomogeneousBSplineCurve.ConicFormAgreement.InvalidTraversal =>
                throw new InvalidDataException("The native conic edge form must turn anticlockwise by at most one turn."),
            _ => throw new InvalidDataException("The native conic edge has an invalid authored form."),
        };
    }

    private FaceRecord Face(JsonElement face, List<LoopRecord> loops, ImmutableArray<EdgeRecord> edges,
        out SurfaceRecord? nativeRayForm)
    {
        Fields(face, ["surface", "nurbs", "domain", "loops"]);
        var intervals = Array(Member(face, "domain"), 2);
        var (u0, u1) = Interval(intervals[0]);
        var (v0, v1) = Interval(intervals[1]);
        var domain = new FaceDomainRecord(u0, v0, u1, v1);
        var rawLoops = Array(Member(face, "loops"));
        Count(rawLoops.GetArrayLength());
        var indices = ImmutableArray.CreateBuilder<int>(rawLoops.GetArrayLength());
        foreach (var loop in rawLoops.EnumerateArray())
        {
            indices.Add(loops.Count);
            loops.Add(Loop(loop, edges));
        }
        var references = indices.MoveToImmutable();

        var nativeSupport = Member(face, "surface");
        var authored = Optional(face, "nurbs");
        var kind = Kind(nativeSupport, "kind");
        if (kind is "sweep" or "blend")
        {
            Check(authored.HasValue, kind == "sweep" ? "A native sweep face requires an authored spline form." :
                "A native blend face requires an authored spline form.");
            nativeRayForm = Surface(authored!.Value);
            var spline = FaceSpline(nativeRayForm);
            return kind == "sweep" ? ReadScrewSweepFace(nativeSupport, spline, references, domain) :
                ReadBlendFace(nativeSupport, spline, references, domain);
        }
        if (authored is { } form)
        {
            SurfaceRecord? label = Surface(nativeSupport, isLabel: true);
            Check(label is CylinderSurfaceRecord or ConeSurfaceRecord or SphereSurfaceRecord or TorusSurfaceRecord or
                PlacedRevolutionSurfaceRecord or BallPatchSurfaceRecord, "The face's support does not admit an authored spline form.");
            var decodedForm = Surface(form);
            nativeRayForm = decodedForm;
            var spline = FaceSpline(decodedForm);
            if (kind == "cylinder" && label is CylinderSurfaceRecord cylinder &&
                decodedForm is HomogeneousSplineSurfaceRecord rational && HasOffCylinderCorner(rational, cylinder))
                label = null;
            return new(spline, references, false, null) { ModeledDomain = domain, SurfaceLabel = label };
        }
        var support = Surface(nativeSupport);
        nativeRayForm = support is SplineSurfaceRecord or HomogeneousSplineSurfaceRecord ? support : null;
        return support is PlanarSurfaceRecord plane ? FaceRecord.FromPlane(plane, domain, references) :
            new FaceRecord(FaceSpline(support), references, false, null) { ModeledDomain = domain };
    }

    private LoopRecord Loop(JsonElement loop, ImmutableArray<EdgeRecord> edges)
    {
        switch (Kind(loop, "kind"))
        {
            case "vertex":
                Fields(loop, ["kind", "vertex"]);
                return LoopRecord.FromVertex(Index(Member(loop, "vertex")));
            case "edges":
                Fields(loop, ["kind", "edges"]);
                var uses = Array(Member(loop, "edges"));
                Check(uses.GetArrayLength() > 0, "An edge loop is empty.");
                Count(uses.GetArrayLength());
                return new([.. uses.EnumerateArray().Select(use => Trim(use, edges))]);
            default:
                throw new InvalidDataException("The native loop kind is invalid.");
        }
    }

    private TrimRecord Trim(JsonElement use, ImmutableArray<EdgeRecord> edges)
    {
        Fields(use, ["edge", "forward", "pcurve"]);
        var pcurve = Member(use, "pcurve");
        Count(1);
        var rational = Kind(pcurve, "kind") switch
        {
            "spline" => false,
            "rational_spline" => true,
            _ => throw new InvalidDataException("The native pcurve kind is invalid."),
        };
        var field = rational ? "homogeneous" : "points";
        Fields(pcurve, ["kind", "knots", field]);
        var points = Array(Member(pcurve, field));
        Count(points.GetArrayLength());
        var knots = Knots(Member(pcurve, "knots"), points.GetArrayLength(), out var degree);
        UvCurveRecord curve = rational ? new HomogeneousSplineCurve2dRecord(degree, [.. points.EnumerateArray().Select(UvWeighted)], knots) :
            new SplineCurve2dRecord(degree, [.. points.EnumerateArray().Select(Point2)], knots);
        var edgeIndex = Index(Member(use, "edge"));
        var trim = new TrimRecord(edgeIndex, null, !Flag(Member(use, "forward")), curve);
        if ((uint)edgeIndex >= (uint)edges.Length)
            return trim;

        var edge = edges[edgeIndex];
        var held = BrepRecord.KnotDomain(knots, degree);
        var active = new TrimIntervalRecord(edge.Start, edge.End);
        // Native pcurves use absolute edge parameters. Keep the entire held spline, and
        // retain the existing wire allowance before assigning a contained active range.
        if (held != active && held.Start <= active.Start && active.End <= held.End &&
            BrepRecord.TrimIntervalMatchesEdge(held, edge))
            trim = trim with { ParameterInterval = active };
        return trim;
    }

    private static ShellRecord Shell(JsonElement shell)
    {
        switch (Kind(shell, "kind"))
        {
            case "faces":
                Fields(shell, ["kind", "faces", "wires"]);
                var faces = Array(Member(shell, "faces"));
                Check(faces.GetArrayLength() > 0, "A face shell is empty.");
                return new([.. faces.EnumerateArray().Select(Side)], Indices(Member(shell, "wires")));
            case "wire":
                Fields(shell, ["kind", "edges"]);
                var edges = Indices(Member(shell, "edges"));
                Check(!edges.IsEmpty, "A wire shell is empty.");
                return new([], edges);
            case "vertex":
                Fields(shell, ["kind", "vertex"]);
                return ShellRecord.FromVertex(Index(Member(shell, "vertex")));
            default:
                throw new InvalidDataException("The native shell kind is invalid.");
        }

        static FaceUseRecord Side(JsonElement face)
        {
            Fields(face, ["face", "forward"]);
            // Reversal in the managed shell is combined with the region side on import.
            return new(Index(Member(face, "face")), Flag(Member(face, "forward")));
        }
    }

    private static NativeRegion Region(JsonElement region)
    {
        Fields(region, ["shells", "void"]);
        return new(Indices(Member(region, "shells")), Flag(Member(region, "void")));
    }

    private readonly record struct NativeRegion(ImmutableArray<int> Shells, bool IsVoid);

    private void Count(int count)
    {
        Check(count <= MaximumItems - _items, "The native geometry exceeds its item budget.");
        _items += count;
    }

    private static (double Start, double End) Interval(JsonElement value)
    {
        var interval = Array(value, 2);
        var (a, b) = (Scalar(interval[0]), Scalar(interval[1]));
        Check(a < b, "A native modeled interval is empty or reversed.");
        return (a, b);
    }

    private static double Scalar(JsonElement value)
    {
        var scalar = Number(value);
        Check(Math.Abs(scalar) <= 1e12, "A native geometric value exceeds its range.");
        return scalar;
    }

    private static double ReadZoneTolerance(JsonElement value)
    {
        var band = Scalar(value);
        Check(band > 0 && band <= 1000, "A native geometry tolerance is outside its range.");
        var zone = band * .5;
        Check(zone > 0, "A native geometry tolerance underflows its zone.");
        return zone;
    }

    private static int Index(JsonElement value) => (int)Unsigned(value, int.MaxValue);
    private static ImmutableArray<int> Indices(JsonElement value) => [.. Array(value).EnumerateArray().Select(Index)];
    private static bool Flag(JsonElement value)
    {
        Boolean(value);
        return value.GetBoolean();
    }

    private static Coordinate3 Point3(JsonElement point)
    {
        _ = Array(point, 3);
        return new(Scalar(point[0]), Scalar(point[1]), Scalar(point[2]));
    }

    private static Coordinate2 Point2(JsonElement point)
    {
        _ = Array(point, 2);
        return new(Scalar(point[0]), Scalar(point[1]));
    }

    private static HomogeneousCoordinate2 UvWeighted(JsonElement point)
    {
        _ = Array(point, 3);
        return new(new(Scalar(point[0]), Scalar(point[1])), Weight(point[2]));
    }

    private static HomogeneousCoordinate3 Weighted(JsonElement point)
    {
        _ = Array(point, 4);
        return new(new(Scalar(point[0]), Scalar(point[1]), Scalar(point[2])), Weight(point[3]));
    }

    private static double Weight(JsonElement value)
    {
        var weight = Scalar(value);
        Check(weight >= 1e-12, "A native rational weight is below its positive minimum.");
        return weight;
    }
}
