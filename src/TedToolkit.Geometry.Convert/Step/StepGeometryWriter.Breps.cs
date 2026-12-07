// Adapts B-rep layout and face topology in SolidCore's solidcore-step/src/write/topology.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Convert.CoordinateConversion;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryWriter
{
    internal const double MinimumBrepDistanceUncertainty = 1e-6;

    /// <summary>Adds a portable B-rep as STEP material regions and open face shells.</summary>
    /// <param name="record">A complete B-rep with finite geometry in millimeters.</param>
    /// <param name="name">The name to use for the emitted solids and surface model.</param>
    /// <returns>The emitted representation items and their primary faces.</returns>
    /// <remarks>
    /// Certified analytic faces use STEP's angular coordinates. Collapsed trims at shared vertices
    /// are represented by the spatial edge loop. An inner bound that collapses to one point uses a vertex loop.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The record or name is null.</exception>
    /// <exception cref="ArgumentException">The record topology or its geometry is invalid.</exception>
    /// <exception cref="NotSupportedException">A shell, interface, edge, trim or support has no supported STEP representation.</exception>
    public StepBrepItems AddBrep(BrepRecord record, string name = "") =>
        AddBrep(record, name, MinimumBrepDistanceUncertainty);

    /// <summary>Adds the geometry of a previously mapped STEP export model.</summary>
    /// <param name="model">The validated B-rep geometry and its selected shell and face orientations.</param>
    /// <param name="name">The name to use for the emitted solids and surface model.</param>
    /// <returns>The emitted representation items and their primary faces.</returns>
    /// <exception cref="ArgumentNullException">The model or name is null.</exception>
    /// <exception cref="ArgumentException">The geometry fails a support or trim check.</exception>
    /// <exception cref="NotSupportedException">A support, edge or trim has no supported STEP representation.</exception>
    public StepBrepItems AddExportModel(StepBrepExportModel model, string name = "") =>
        AddExportModel(model, name, MinimumBrepDistanceUncertainty);

    internal StepBrepItems AddBrep(BrepRecord record, string name, double distanceUncertainty)
    {
        ArgumentNullException.ThrowIfNull(record);
        ArgumentNullException.ThrowIfNull(name);
        return AddExportModel(StepBrepExportModel.Create(record), name, distanceUncertainty);
    }

    private StepBrepItems AddExportModel(StepBrepExportModel model, string name, double distanceUncertainty)
    {
        ArgumentNullException.ThrowIfNull(model);
        ArgumentNullException.ThrowIfNull(name);
        foreach (var vertex in model.Geometry.Vertices)
            distanceUncertainty = Math.Max(distanceUncertainty, vertex.Tolerance);
        return new BrepOutput(this, model.Geometry, distanceUncertainty).Write(model.Bodies, new(name));
    }

    private sealed partial class BrepOutput
    {
        private readonly record struct WrittenFaceSupport(ulong Id, StepSurfaceParameterMap? ParameterMap, bool ReversesNormal,
            ISampledTrimChart? SampledChart = null);

        private static readonly Derived DerivedValue = new();
        private readonly StepGeometryWriter _geometry;
        private readonly BrepRecord _record;
        private readonly double _distanceUncertainty;
        private readonly ulong[] _vertices;
        private readonly ulong[] _edges;
        private readonly (ulong Id, bool Reversed)[] _faces;
        private readonly WrittenFaceSupport[] _supports;
        private readonly List<(int Face, TrimRecord Trim)>?[] _edgeUses;

        internal BrepOutput(StepGeometryWriter geometry, BrepRecord record, double distanceUncertainty)
        {
            _geometry = geometry;
            _record = record;
            _distanceUncertainty = distanceUncertainty;
            _vertices = new ulong[record.Vertices.Length];
            _edges = new ulong[record.Edges.Length];
            _faces = new (ulong, bool)[record.Faces.Length];
            _supports = new WrittenFaceSupport[record.Faces.Length];
            _edgeUses = new List<(int, TrimRecord)>?[record.Edges.Length];

            for (var face = 0; face < record.Faces.Length; face++)
                PrepareFaceLoops(face);
        }

        internal StepBrepItems Write(ImmutableArray<StepBrepExportBody> bodies, Text name)
        {
            var solids = ImmutableArray.CreateBuilder<ulong>();
            var open = ImmutableArray.CreateBuilder<StepParameter>();
            foreach (var body in bodies)
            {
                if (body.Kind == StepTopologyBodyKind.ShellModel)
                {
                    foreach (var sheet in body.Shells)
                        open.Add(new Reference(Shell(sheet)));
                    continue;
                }
                var outer = new Reference(Shell(body.Shells[0]));
                var cavities = ImmutableArray.CreateBuilder<StepParameter>(body.Shells.Length - 1);
                foreach (var use in body.Shells.Skip(1))
                {
                    var cavity = new Reference(Shell(use));
                    cavities.Add(new Reference(_geometry._writer.AddDistinct("ORIENTED_CLOSED_SHELL", Unnamed, DerivedValue,
                        cavity, Flag(use.IsForward))));
                }
                solids.Add(cavities.Count == 0
                    ? _geometry._writer.AddDistinct("MANIFOLD_SOLID_BREP", name, outer)
                    : _geometry._writer.AddDistinct("BREP_WITH_VOIDS", name, outer, new List(cavities.MoveToImmutable())));
            }
            ulong? model = open.Count == 0 ? null
                : _geometry._writer.AddDistinct("SHELL_BASED_SURFACE_MODEL", name, new List(open.ToImmutable()));
            return new(solids.ToImmutable(), model, [.. _faces.Select(face => face.Id)]);
        }

        private ulong Shell(StepBrepExportShell shell)
        {
            ImmutableArray<StepBrepExportFace> faces = shell.IsClosed
                ? shell.Faces : [.. shell.Faces.DistinctBy(static face => face.FaceIndex)];
            var entries = ImmutableArray.CreateBuilder<StepParameter>(faces.Length);
            foreach (var face in faces)
                entries.Add(new Reference(Face(face)));
            return _geometry._writer.AddDistinct(shell.IsClosed ? "CLOSED_SHELL" : "OPEN_SHELL", Unnamed, new List(entries.MoveToImmutable()));
        }

        private ulong Face(StepBrepExportFace face)
        {
            var index = face.FaceIndex;
            var reversed = face.IsReversed;
            var written = _faces[index];
            if (written.Id != 0)
                return written.Reversed == reversed ? written.Id : _geometry._writer.AddDistinct("ORIENTED_FACE", Unnamed,
                    DerivedValue, new Reference(written.Id), Flag(false));

            var support = Support(index);
            var bounds = ImmutableArray.CreateBuilder<StepParameter>(face.Bounds.Length);
            foreach (var bound in face.Bounds)
            {
                var loop = Loop(bound);
                bounds.Add(new Reference(_geometry._writer.AddDistinct(bound.IsOuter ? "FACE_OUTER_BOUND" : "FACE_BOUND",
                    Unnamed, new Reference(loop), Flag(true))));
            }
            var id = _geometry._writer.AddDistinct("ADVANCED_FACE", Unnamed, new List(bounds.MoveToImmutable()),
                new Reference(support.Id), Flag(reversed == support.ReversesNormal));
            _faces[index] = (id, reversed);
            return id;
        }

        private ulong Loop(StepBrepExportBound loop)
        {
            if (loop.VertexIndex is int point)
                return _geometry._writer.AddDistinct("VERTEX_LOOP", Unnamed, new Reference(Vertex(point)));
            var entries = ImmutableArray.CreateBuilder<StepParameter>(loop.Edges.Length);
            foreach (var use in loop.Edges)
            {
                var edge = new Reference(Edge(use.EdgeIndex));
                entries.Add(new Reference(_geometry._writer.AddDistinct("ORIENTED_EDGE", Unnamed, DerivedValue,
                    DerivedValue, edge, Flag(use.IsForward))));
            }
            return _geometry._writer.AddDistinct("EDGE_LOOP", Unnamed, new List(entries.MoveToImmutable()));
        }

        private WrittenFaceSupport Support(int index)
        {
            if (_supports[index].Id != 0)
                return _supports[index];
            var face = _record.Faces[index];
            ISurface3d surface;
            if (face.Plane is { } plane)
                surface = SurfaceConverter.ReadPlane(plane);
            else
            {
                var form = SurfaceConverter.ReadSpline(face.Surface!);
                if (TryWriteSweptSupport(form, face.SurfaceLabel, out var swept))
                    return _supports[index] = swept;
                var candidate = face.SurfaceLabel is null or ExactRoundSurfaceRecord
                    ? form.RecognizeAnalyticSupport(_distanceUncertainty)
                    : ReadCertifiedAnalyticLabel(form, face.SurfaceLabel, _distanceUncertainty);
                if (candidate is { } analytic &&
                    TryReadAnalyticSense(face, form, analytic, out var reversesNormal))
                {
                    var domain = face.ModeledDomain ?? new(form.DomainU.Start, form.DomainV.Start, form.DomainU.End, form.DomainV.End);
                    return _supports[index] = new(_geometry.AddSurface(analytic), null, reversesNormal,
                        new AnalyticTrimChart(form, analytic, domain, _distanceUncertainty));
                }
                surface = form;
            }
            var id = _geometry.AddSurface(surface, out var map);
            return _supports[index] = new(id, map, map.Determinant < 0);
        }

        private ulong Vertex(int index)
        {
            if (_vertices[index] == 0)
            {
                var point = new Reference(_geometry.AddPoint(Read(_record.Vertices[index].Point)));
                _vertices[index] = _geometry._writer.AddDistinct("VERTEX_POINT", Unnamed, point);
            }
            return _vertices[index];
        }

        private ulong Edge(int index)
        {
            if (_edges[index] != 0)
                return _edges[index];
            var edge = _record.Edges[index];
            var start = new Reference(Vertex(edge.StartVertex!.Value));
            var end = new Reference(Vertex(edge.EndVertex!.Value));
            var spatial = _geometry.AddCurve(EdgeSupport(edge));
            var uses = _edgeUses[index]!;
            if (uses.Count <= 2)
            {
                var associated = ImmutableArray.CreateBuilder<StepParameter>(uses.Count);
                foreach (var (face, trim) in uses)
                {
                    var support = Support(face);
                    if (support.ParameterMap is { } map)
                    {
                        var (spline, rational) = TrimSpline(trim);
                        associated.Add(new Reference(_geometry.AddMappedParameterSpline(support.Id, spline, rational, map)));
                    }
                    else if (support.SampledChart is { } chart && TryAddSampledTrim(support.Id, chart, trim) is ulong parameter)
                        associated.Add(new Reference(parameter));
                }
                if (associated.Count > 0)
                {
                    var kind = associated.Count == 2 && uses[0].Face == uses[1].Face ? "SEAM_CURVE" : "SURFACE_CURVE";
                    spatial = _geometry._writer.AddShared(kind, Unnamed, new Reference(spatial), new List(associated.ToImmutable()),
                        new Enumeration("CURVE_3D"));
                }
            }
            return _edges[index] = _geometry._writer.AddDistinct("EDGE_CURVE", Unnamed, start, end, new Reference(spatial), Flag(true));
        }

        private static ICurve3d EdgeSupport(EdgeRecord edge)
        {
            var curve = BrepConverter.ReadCurve(edge.Curve);
            var interval = new ParameterInterval(edge.Start, edge.End);
            return curve switch
            {
                LineSegment3d segment => new Line3d(segment.Start, segment.End.OffsetFrom(segment.Start)),
                CurveOnSurface trace => FitSurfaceTrace(trace, interval, edge.Tolerance),
                _ when interval.HasSameBounds(curve.DomainStart, curve.DomainEnd) => curve,
                BSplineCurve spline => spline.Extract(interval),
                HomogeneousBSplineCurve spline => spline.Extract(interval),
                Polyline3d polyline => polyline.ToBSplineCurve().Extract(interval),
                _ => curve,
            };
        }

        private static (HomogeneousBSplineCurve Spline, bool Rational) TrimSpline(TrimRecord trim)
        {
            var (spline, rational) = trim.ParameterCurve is UvCurveRecord record
                ? UvCurveConverter.ReadCurve(record) switch
                {
                    BSplineCurve2d polynomial => (polynomial.EmbeddedCurve, false),
                    HomogeneousBSplineCurve2d homogeneous => (homogeneous.EmbeddedCurve, true),
                    _ => throw new NotSupportedException("The trim does not provide a planar spline."),
                }
                : BrepConverter.ReadCurve(trim.ParameterCurve) switch
                {
                    LineSegment3d segment => (new HomogeneousBSplineCurve(1, [new(segment.Start.OffsetFrom(default), 1),
                        new(segment.End.OffsetFrom(default), 1)], [0, 0, 1, 1]), false),
                    Polyline3d polyline => (polyline.ToBSplineCurve().ToHomogeneousCurve(), false),
                    BSplineCurve polynomial => (polynomial.ToHomogeneousCurve(), !polynomial.Weights.IsEmpty),
                    HomogeneousBSplineCurve homogeneous => (homogeneous, true),
                    _ => throw new NotSupportedException("The trim does not provide a planar spline."),
                };
            if (trim.ParameterInterval is { } interval && (interval.Start != spline.DomainStart || interval.End != spline.DomainEnd))
                spline = spline.Extract(new(interval.Start, interval.End));
            return (spline, rational);
        }
    }
}
