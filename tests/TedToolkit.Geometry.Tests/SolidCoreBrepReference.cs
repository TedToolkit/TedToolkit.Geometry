using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

// The prepared fixtures use the canonical ordering and UV charts shared by SolidCore record versions 4 and 5.
internal static class SolidCoreBrepReference
{
    internal static BrepRecord Read(JsonElement source, int? circularBlendFace = null)
    {
        var (vertices, edges, loops, faces) = ReadGeometry(source, circularBlendFace);
        var shells = source.GetProperty("shells");
        var regions = source.GetProperty("regions");
        if (shells.GetArrayLength() != 1 || Kind(shells[0]) != "faces" || regions.GetArrayLength() is not (1 or 2))
            throw new InvalidDataException("The prepared fixture must contain one open or closed face shell.");
        var directions = shells[0].GetProperty("faces").EnumerateArray().Select(ReadFaceUse).ToArray();
        var wires = shells[0].GetProperty("wires").EnumerateArray().Select(e => e.GetInt32()).ToImmutableArray();
        // SolidCore records store the full intersection band. The kernel uses its half-width.
        var tolerance = source.GetProperty("tolerance").GetDouble() * .5;
        ReanchorRadialCycles(edges, faces, loops, directions, reverseShell: regions.GetArrayLength() == 2);
        if (regions.GetArrayLength() == 1)
        {
            var sides = directions.Concat(directions.Select(face => face with { IsReversed = !face.IsReversed }));
            return new(BrepRecord.CurrentVersion, vertices, [.. edges], [.. loops], [.. faces], [new([.. sides], wires)],
                [new(true, false, [new(0, false)])]) { Tolerance = tolerance };
        }
        return new(BrepRecord.CurrentVersion, vertices, [.. edges], [.. loops], [.. faces], [new([.. directions], wires)],
            [new(true, false, [new(0, true)]), new(false, regions[1].GetProperty("void").GetBoolean(), [new(0, false)])])
            { Tolerance = tolerance };
    }

    internal static BrepRecord ReadMaterialBody(JsonElement source, bool includeRadialUses = false)
    {
        var (vertices, edges, loops, faces) = ReadGeometry(source, null);
        var nativeRegions = source.GetProperty("regions").EnumerateArray().ToArray();
        var closed = nativeRegions.Skip(1).ToDictionary(
            region => region.GetProperty("shells")[0].GetInt32(), region => region.GetProperty("void").GetBoolean());
        var shells = source.GetProperty("shells").EnumerateArray().Select((shell, index) => Kind(shell) switch
        {
            "faces" => new ShellRecord(ReadSides(shell.GetProperty("faces"), closed.ContainsKey(index)),
                [.. shell.GetProperty("wires").EnumerateArray().Select(e => e.GetInt32())]),
            "wire" => new ShellRecord([], [.. shell.GetProperty("edges").EnumerateArray().Select(e => e.GetInt32())]),
            "vertex" => ShellRecord.FromVertex(shell.GetProperty("vertex").GetInt32()),
            _ => throw new InvalidDataException("Unexpected kind of shell in the native fixture."),
        }).ToImmutableArray();
        var regions = nativeRegions.Select((region, i) => new RegionRecord(i == 0, region.GetProperty("void").GetBoolean(),
            [.. region.GetProperty("shells").EnumerateArray().Select((shell, position) =>
            {
                var index = shell.GetInt32();
                // SolidCore orients each closed shell out of its material, including cavity walls.
                var enclosesHere = i != 0 && position == 0;
                return new ShellUseRecord(index, closed.TryGetValue(index, out var insideIsVoid) && insideIsVoid == enclosesHere);
            })])).ToImmutableArray();
        if (includeRadialUses)
        {
            var sides = regions.SelectMany(region => region.Shells.SelectMany(use => shells[use.Shell].Faces.Select(side =>
                side with { IsReversed = side.IsReversed ^ use.IsReversed }))).ToArray();
            ReanchorRadialCycles(edges, faces, loops, sides, reverseShell: false);
        }
        else
        {
            for (var i = 0; i < edges.Length; i++)
                edges[i] = edges[i] with { Uses = null };
        }
        return new(BrepRecord.CurrentVersion, vertices, [.. edges],
            [.. loops], [.. faces], shells, regions) { Tolerance = source.GetProperty("tolerance").GetDouble() * .5 };

        static ImmutableArray<FaceUseRecord> ReadSides(JsonElement faces, bool isClosed)
        {
            var sides = faces.EnumerateArray().Select(ReadFaceUse).ToArray();
            return isClosed ? [.. sides] : [.. sides, .. sides.Select(side => side with { IsReversed = !side.IsReversed })];
        }
    }

    private static FaceUseRecord ReadFaceUse(JsonElement face) =>
        new(face.GetProperty("face").GetInt32(), face.GetProperty("forward").GetBoolean());

    private static (ImmutableArray<VertexRecord> Vertices, EdgeRecord[] Edges, List<LoopRecord> Loops, List<FaceRecord> Faces)
        ReadGeometry(JsonElement source, int? circularBlendFace)
    {
        if (source.GetProperty("version").GetInt32() is not (4 or 5))
            throw new InvalidDataException("Unexpected SolidCore B-rep fixture version.");
        var vertices = source.GetProperty("vertices").EnumerateArray().Select(v => new VertexRecord(Coordinate(v.GetProperty("point")), null)
        {
            Tolerance = v.GetProperty("tolerance").GetDouble(),
        });
        var edges = source.GetProperty("edges").EnumerateArray().Select(ReadEdge).ToArray();
        var loops = new List<LoopRecord>();
        var faces = new List<FaceRecord>();
        foreach (var face in source.GetProperty("faces").EnumerateArray())
        {
            var ids = ImmutableArray.CreateBuilder<int>();
            foreach (var loop in face.GetProperty("loops").EnumerateArray())
            {
                ids.Add(loops.Count);
                loops.Add(Kind(loop) == "vertex"
                    ? LoopRecord.FromVertex(loop.GetProperty("vertex").GetInt32())
                    : new([.. loop.GetProperty("edges").EnumerateArray().Select(ReadTrim)]));
            }
            var surface = face.GetProperty("surface");
            var domain = face.GetProperty("domain");
            var bounds = new FaceDomainRecord(domain[0][0].GetDouble(), domain[1][0].GetDouble(),
                domain[0][1].GetDouble(), domain[1][1].GetDouble());
            var faceLoops = ids.ToImmutable();
            if (face.TryGetProperty("nurbs", out var form))
            {
                var label = Kind(surface) is "cylinder" or "cone" or "sphere" or "torus" or "ball_patch"
                    ? ReadSurface(surface) : null;
                var blend = faces.Count == circularBlendFace ? ReadCircularBlend(surface) : null;
                faces.Add(new(ReadSplineSurface(form), faceLoops, false, null)
                    { ModeledDomain = bounds, SurfaceLabel = label, ProceduralBlend = blend });
            }
            else
            {
                var geometry = ReadSurface(surface);
                faces.Add(geometry switch
                {
                    PlanarSurfaceRecord plane => FaceRecord.FromPlane(plane, bounds, faceLoops),
                    SplineSurfaceRecord spline => new(spline, faceLoops, false, null) { ModeledDomain = bounds },
                    _ => throw new InvalidDataException("The curved fixture face needs its authored spline chart."),
                });
            }
        }

        return ([.. vertices], edges, loops, faces);
    }

    private static void ReanchorRadialCycles(EdgeRecord[] edges, List<FaceRecord> faces, List<LoopRecord> loops,
        FaceUseRecord[] sides, bool reverseShell)
    {
        // Open sheets can visit a seam in the opposite order from the native
        // record. Rotate its cycle to the first managed occurrence.
        var visited = new bool[edges.Length];
        foreach (var side in sides)
        {
            var face = faces[side.Face];
            var reversed = side.IsReversed ^ reverseShell;
            for (var loop = 0; loop < face.Loops.Length; loop++)
            {
                var trims = loops[face.Loops[loop]].Trims;
                for (var j = 0; j < trims.Length; j++)
                {
                    var position = reversed ? trims.Length - 1 - j : j;
                    var trim = trims[position];
                    if (trim.Edge is not { } id || visited[id])
                        continue;
                    visited[id] = true;
                    var edge = edges[id];
                    if (edge.Uses is not { } cycle)
                        continue;
                    var first = cycle.IndexOf(new(side.Face, loop, position, trim.IsReversed));
                    if (first < 0)
                        throw new InvalidDataException("The native radial cycle is missing a face occurrence.");
                    if (first > 0)
                        edges[id] = edge with { Uses = [.. cycle.Skip(first), .. cycle.Take(first)] };
                }
            }
        }
    }

    private static EdgeRecord ReadEdge(JsonElement edge)
    {
        var source = edge.GetProperty("curve");
        var interval = edge.GetProperty("interval");
        var (start, end) = (interval[0].GetDouble(), interval[1].GetDouble());
        var hasForm = edge.TryGetProperty("nurbs", out var form);
        var curve = ReadCurve(hasForm ? form : source, start, end);
        var label = hasForm && Kind(source) is ("circle" or "ellipse") ? ReadCurve(source, start, end) : null;
        var vertices = edge.GetProperty("vertices");
        return new(curve, start, end, vertices[0].GetInt32(), vertices[1].GetInt32(), false, null)
        {
            CurveLabel = label,
            Tolerance = edge.GetProperty("tolerance").GetDouble(),
            Uses = [.. edge.GetProperty("uses").EnumerateArray().Select(use =>
                new EdgeUseReferenceRecord(use.GetProperty("face").GetInt32(), use.GetProperty("loop").GetInt32(),
                    use.GetProperty("position").GetInt32(), use.GetProperty("upper").GetBoolean()))],
        };
    }

    private static CurveRecord ReadCurve(JsonElement source, double start, double end)
    {
        switch (Kind(source))
        {
            case "line":
                var a = Coordinate(source.GetProperty("start"));
                var b = Coordinate(source.GetProperty("end"));
                return new SplineCurveRecord(1, [At(start), At(end)], [start, start, end, end], []);

                Coordinate3 At(double t) => new(double.Lerp(a.X, b.X, t), double.Lerp(a.Y, b.Y, t), double.Lerp(a.Z, b.Z, t));
            case "circle":
                var circle = Frame(source.GetProperty("frame"));
                return new CircleRecord(circle.Origin, circle.XAxis, circle.YAxis, source.GetProperty("radius").GetDouble());
            case "ellipse":
                var ellipse = Frame(source.GetProperty("frame"));
                var radii = source.GetProperty("radii");
                return new EllipseRecord(ellipse.Origin, ellipse.XAxis, ellipse.YAxis, radii[0].GetDouble(), radii[1].GetDouble());
            case "polyline":
                return new PolylineRecord([.. source.GetProperty("points").EnumerateArray().Select(Coordinate)]);
            case "spline":
                var knots = Numbers(source.GetProperty("knots"));
                var points = source.GetProperty("points");
                return new SplineCurveRecord(knots.Length - points.GetArrayLength() - 1, [.. points.EnumerateArray().Select(Coordinate)],
                    knots, []);
            case "rational_spline":
                var rationalKnots = Numbers(source.GetProperty("knots"));
                var controls = source.GetProperty("homogeneous");
                return new HomogeneousSplineCurveRecord(rationalKnots.Length - controls.GetArrayLength() - 1,
                    [.. controls.EnumerateArray().Select(p => new HomogeneousCoordinate3(Coordinate(p), p[3].GetDouble()))], rationalKnots);
            case "surface_intersection":
                var surfaces = source.GetProperty("surfaces");
                return new SurfaceIntersectionCurveRecord(ReadSurface(surfaces[0]), ReadSurface(surfaces[1]),
                    ReadCurve(source.GetProperty("leader"), start, end), source.GetProperty("tolerance").GetDouble());
            default:
                throw new InvalidDataException($"Unexpected native edge curve {Kind(source)}.");
        }
    }

    private static SurfaceRecord ReadSurface(JsonElement surface) => Kind(surface) switch
    {
        "plane" => new PlaneSurfaceRecord(Coordinate(surface.GetProperty("origin")),
            Coordinate(surface.GetProperty("u_axis")), Coordinate(surface.GetProperty("v_axis"))),
        "plane_through" => new PlaneThroughPointsRecord(Coordinate(surface.GetProperty("origin")),
            Coordinate(surface.GetProperty("u_point")), Coordinate(surface.GetProperty("v_point"))),
        "cylinder" => new CylinderSurfaceRecord(Frame(surface.GetProperty("frame")), surface.GetProperty("radius").GetDouble()),
        "cone" when surface.GetProperty("half_angle").GetDouble() == 0 =>
            new CylinderSurfaceRecord(Frame(surface.GetProperty("frame")), surface.GetProperty("radius_at_origin").GetDouble()),
        "cone" => new ConeSurfaceRecord(Frame(surface.GetProperty("frame")), surface.GetProperty("radius_at_origin").GetDouble(),
            surface.GetProperty("half_angle").GetDouble()),
        "sphere" => new SphereSurfaceRecord(Frame(surface.GetProperty("frame")), surface.GetProperty("radius").GetDouble()),
        "torus" => new TorusSurfaceRecord(Frame(surface.GetProperty("frame")), surface.GetProperty("major_radius").GetDouble(),
            surface.GetProperty("minor_radius").GetDouble(), surface.TryGetProperty("tube_start", out var tube) ? tube.GetDouble() : 0),
        "ball_patch" => new BallPatchSurfaceRecord(Coordinate(surface.GetProperty("center")), surface.GetProperty("radius").GetDouble()),
        "spline" or "rational_spline" => ReadSplineSurface(surface),
        _ => throw new InvalidDataException($"Unexpected native surface {Kind(surface)}."),
    };

    private static SplineSurfaceRecord ReadSplineSurface(JsonElement surface)
    {
        var rational = Kind(surface) == "rational_spline";
        var net = surface.GetProperty(rational ? "homogeneous" : "points");
        var u = Numbers(surface.GetProperty("u_knots"));
        var v = Numbers(surface.GetProperty("v_knots"));
        var entries = net.EnumerateArray().SelectMany(row => row.EnumerateArray()).ToArray();
        var weights = rational ? entries.Select(p => p[3].GetDouble()).ToImmutableArray() : [];
        var controls = rational ? entries.Select((p, i) => new Coordinate3(p[0].GetDouble() / weights[i],
            p[1].GetDouble() / weights[i], p[2].GetDouble() / weights[i])) : entries.Select(Coordinate);
        return new(u.Length - net.GetArrayLength() - 1, v.Length - net[0].GetArrayLength() - 1, [.. controls], u, v, weights);
    }

    internal static ProceduralBlendSurfaceRecord ReadCircularBlendSurface(JsonElement face)
    {
        var blend = ReadCircularBlend(face.GetProperty("surface"));
        return new(blend.Definition, ReadSplineSurface(face.GetProperty("nurbs")), blend.FormDeviationBound, blend.Map);
    }

    private static ProceduralBlendFaceRecord ReadCircularBlend(JsonElement surface)
    {
        var definition = surface.GetProperty("definition").GetProperty("procedural");
        var order = definition.GetProperty("order").GetInt32();
        if (order != 1)
            throw new InvalidDataException("The fixture requires a circular blend.");
        var sides = definition.GetProperty("sides");
        var offsets = definition.GetProperty("radius").GetProperty("Constant").GetProperty("offsets");
        var map = definition.GetProperty("map");
        var leader = definition.GetProperty("leader");
        var (degree, knots, points, weights) = ReadBlendCurve(leader);
        CurveRecord curve = weights.IsEmpty ? new SplineCurveRecord(degree, [.. points.Select(Coordinate)], knots, []) :
            new HomogeneousSplineCurveRecord(degree, [.. points.Select((p, i) => new HomogeneousCoordinate3(Coordinate(p), weights[i]))], knots);
        return new(new(Support(0), Support(1), curve, order, 1e-9), definition.GetProperty("bound").GetDouble(),
            new(Uv(map.GetProperty("a")), Uv(map.GetProperty("b")), map.GetProperty("swapped").GetBoolean()));

        ProceduralBlendSupportRecord Support(int index)
        {
            var support = definition.GetProperty("supports")[index].GetProperty("Nurbs");
            var form = support.GetProperty("form");
            var authored = form.GetProperty("points").EnumerateArray().Select(Coordinate).ToArray();
            var entry = form.GetProperty("weights");
            var w = entry.ValueKind == JsonValueKind.Array ? Numbers(entry) : [];
            var controls = w.IsEmpty ? authored : authored.Select((p, i) => new Coordinate3(p.X / w[i], p.Y / w[i], p.Z / w[i])).ToArray();
            var net = new SplineSurfaceRecord(form.GetProperty("u_degree").GetInt32(), form.GetProperty("v_degree").GetInt32(),
                [.. controls], Numbers(form.GetProperty("u_knots")), Numbers(form.GetProperty("v_knots")), w);
            var (seedDegree, seedKnots, seedPoints, seedWeights) = ReadBlendCurve(definition.GetProperty("seeds")[index]);
            UvCurveRecord seed = seedWeights.IsEmpty ? new SplineCurve2dRecord(seedDegree, [.. seedPoints.Select(Uv)], seedKnots) :
                new HomogeneousSplineCurve2dRecord(seedDegree,
                    [.. seedPoints.Select((p, i) => new HomogeneousCoordinate2(Uv(p), seedWeights[i]))], seedKnots);
            return new(net, seed, sides[index].GetDouble() * offsets[index].GetDouble())
            {
                SplineKind = Enum.Parse<ProceduralBlendSupportKindRecord>(support.GetProperty("kind").GetString()!),
            };
        }

        static (int Degree, ImmutableArray<double> Knots, JsonElement[] Points, ImmutableArray<double> Weights) ReadBlendCurve(JsonElement value)
        {
            var weight = value.GetProperty("weights");
            return (value.GetProperty("degree").GetInt32(), Numbers(value.GetProperty("knots")),
                value.GetProperty("points").EnumerateArray().ToArray(), weight.ValueKind == JsonValueKind.Array ? Numbers(weight) : []);
        }
    }

    private static TrimRecord ReadTrim(JsonElement trim)
    {
        var source = trim.GetProperty("pcurve");
        var knots = Numbers(source.GetProperty("knots"));
        UvCurveRecord curve;
        if (Kind(source) == "spline")
        {
            var points = source.GetProperty("points");
            curve = new SplineCurve2dRecord(knots.Length - points.GetArrayLength() - 1,
                [.. points.EnumerateArray().Select(Uv)], knots);
        }
        else if (Kind(source) == "rational_spline")
        {
            var points = source.GetProperty("homogeneous");
            curve = new HomogeneousSplineCurve2dRecord(knots.Length - points.GetArrayLength() - 1,
                [.. points.EnumerateArray().Select(p => new HomogeneousCoordinate2(Uv(p), p[2].GetDouble()))], knots);
        }
        else
            throw new InvalidDataException($"Unexpected native UV curve {Kind(source)}.");
        return new(trim.GetProperty("edge").GetInt32(), null, !trim.GetProperty("forward").GetBoolean(), curve);
    }

    private static string? Kind(JsonElement value) => value.GetProperty("kind").GetString();
    private static Coordinate3 Coordinate(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble());
    private static Coordinate2 Uv(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble());
    private static ImmutableArray<double> Numbers(JsonElement value) => [.. value.EnumerateArray().Select(n => n.GetDouble())];
    private static FrameRecord Frame(JsonElement frame) => new(Coordinate(frame.GetProperty("origin")),
        Coordinate(frame.GetProperty("x_axis")), Coordinate(frame.GetProperty("y_axis")));
}
