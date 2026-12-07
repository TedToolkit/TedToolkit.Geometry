// SPDX-License-Identifier: Apache-2.0
// Adapts the per-face and per-edge refusal paths in solidcore-tess/src/mesher/mod.rs and stats.rs. See NOTICE.

using System.Collections.Immutable;
using System.Globalization;
using System.Runtime.ExceptionServices;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

/// <summary>Identifies a source face that could not be triangulated.</summary>
/// <param name="Face">The zero-based face index.</param>
/// <param name="Edge">The source edge involved, when the refusal is specific to an edge.</param>
/// <param name="Reason">The geometric or tessellation failure.</param>
public readonly record struct BrepUnmeshedFace(int Face, int? Edge, string Reason);

/// <summary>Identifies a wire edge omitted from a partial tessellation.</summary>
/// <param name="Edge">The zero-based edge index.</param>
/// <param name="Reason">The reason the edge could not be sampled.</param>
public readonly record struct BrepUnsampledEdge(int Edge, string Reason);

public sealed partial record BrepMesh
{
    /// <summary>Gets the omitted source faces in face index order.</summary>
    public ImmutableArray<BrepUnmeshedFace> UnmeshedFaces { get; init; } = [];

    /// <summary>Gets the omitted wire edges in edge index order.</summary>
    /// <remarks>A shared edge failure is reported on each of its incident faces instead.</remarks>
    public ImmutableArray<BrepUnsampledEdge> UnsampledEdges { get; init; } = [];
}

public static partial class BrepTessellator
{
    /// <summary>Meshes the available faces and edges and reports the geometry it could not mesh.</summary>
    /// <param name="record">The portable body with coherent topology references.</param>
    /// <param name="options">The shared edge and face sampling criteria.</param>
    /// <returns>The available mesh and its indexed refusals. A failed edge has an empty sample array.</returns>
    /// <remarks>Faces with no evaluable chart, a failed shared edge, or a trim that disagrees with its edge's parameter range or spatial samples are omitted as a whole.
    /// The remaining faces retain the original source face and edge indices.</remarks>
    /// <exception cref="ArgumentNullException">The record or options are null.</exception>
    /// <exception cref="ArgumentException">The body cannot be reconstructed.</exception>
    /// <exception cref="NotSupportedException">The body has faces and none can be meshed.</exception>
    public static BrepMesh TessellateAvailable(BrepRecord record, BrepTessellationOptions options)
    {
        ArgumentNullException.ThrowIfNull(record);
        ArgumentNullException.ThrowIfNull(options);
        return CreateAvailablePlan(record, options, checkAuthoredTrimRanges: true).Build(includeOpenGeometry: true);
    }

    private static Plan CreateAvailablePlan(BrepRecord record, BrepTessellationOptions options, bool keepTriangleParameters = false,
        bool checkAuthoredTrimRanges = false)
    {
        var refusals = new Refusals();

        // Keep the topology addresses while Record validates the full snapshot. Refused supports are never sampled.
        if (!record.Edges.IsDefault)
        {
            ImmutableArray<EdgeRecord>.Builder? edges = null;
            for (var i = 0; i < record.Edges.Length; i++)
            {
                if (record.Edges[i] is not { Curve: not null } edge || (edge.End > edge.Start && double.IsFinite(edge.End - edge.Start)))
                    continue;
                refusals.Edges.Add(i, string.Create(CultureInfo.InvariantCulture,
                    $"The edge interval [{edge.Start:R}, {edge.End:R}] must be finite and increasing."));
                edges ??= record.Edges.ToBuilder();
                edges[i] = edge with { Curve = new SegmentRecord(default, default), CurveLabel = null, Start = 0, End = 1 };
            }
            if (edges is not null)
                record = record with { Edges = edges.MoveToImmutable() };
        }
        if (!record.Faces.IsDefault)
        {
            ImmutableArray<FaceRecord>.Builder? faces = null;
            for (var i = 0; i < record.Faces.Length; i++)
            {
                if (record.Faces[i] is not { Plane: null, Surface: null } face)
                    continue;
                refusals.Faces.Add(i, new(i, null, "The face has no authored surface chart."));
                faces ??= record.Faces.ToBuilder();
                faces[i] = face with
                {
                    Plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)),
                    ModeledDomain = new(0, 0, 1, 1), SurfaceLabel = null, ProceduralBlend = null,
                };
            }
            if (faces is not null)
                record = record with { Faces = faces.MoveToImmutable() };
        }
        return new(BrepConverter.ToKernel(record), options: options, refusals: refusals, keepTriangleParameters: keepTriangleParameters)
        {
            CheckAuthoredTrimRanges = checkAuthoredTrimRanges,
        };
    }

    private sealed class Refusals
    {
        internal Dictionary<int, string> Edges { get; } = [];
        internal Dictionary<int, BrepUnmeshedFace> Faces { get; } = [];
    }

    private sealed partial class Plan
    {
        internal bool CheckAuthoredTrimRanges { get; init; }

        private void PrepareAvailableEdges(Refusals failed)
        {
            var readings = ReadAvailableFacetAngles(failed);
            if (readings is null && options is { MaximumPlanningDegreeOfParallelism: > 1 } settings && _edges.Length > 1)
                readings = ReadAdaptiveEdges(Enumerable.Range(0, _edges.Length)
                    .Where(index => !failed.Edges.ContainsKey(index) && _edges[index].Vertices.IsDefault), settings, deferFailures: false);
            for (var i = 0; i < _edges.Length; i++)
            {
                if (!failed.Edges.ContainsKey(i))
                {
                    try
                    {
                        var reading = readings?[i] ?? default;
                        if (reading.DeferredFailure is { } failure)
                            ExceptionDispatchInfo.Throw(failure);
                        if (reading.Refusal is { } reason)
                            failed.Edges.Add(i, reason);
                        else
                        {
                            if (reading.Nodes is { } nodes)
                                _edges[i] = AppendAdaptiveSamples(body.GetEdge(new(i)), nodes, reading.Limit);
                            else
                                _ = SampleEdge(new(i));
                            continue;
                        }
                    }
                    catch (Exception error) when (IsGeometryRefusal(error))
                    {
                        failed.Edges.Add(i, error.Message);
                    }
                }
                _edges[i] = new([], null);
                foreach (var use in body.GetRadialEdgeUses(new(i)))
                    failed.Faces.TryAdd(use.Face.Index, new(use.Face.Index, i, failed.Edges[i]));
            }
        }

        private FaceBoundaryRead[]? ReadFaceBoundaries(Refusals failed, int[] orientations, bool includeOpenGeometry, int degree)
        {
            var faces = new List<int>();
            for (var index = 0; index < orientations.Length; index++)
                if ((includeOpenGeometry || orientations[index] != 0) && !failed.Faces.ContainsKey(index))
                    faces.Add(index);
            if (faces.Count < 2)
                return null;

            // Edge samples have been committed. The checks read those samples before any face can add vertices.
            var readings = new FaceBoundaryRead[orientations.Length];
            Parallel.ForEach(faces, new ParallelOptions { MaxDegreeOfParallelism = degree }, index =>
            {
                try
                {
                    readings[index] = new(CheckFaceBoundary(new(index)), null);
                }
                catch (Exception error)
                {
                    // Replay exceptions only if the serial face loop reaches this face in the current round.
                    readings[index] = new(null, error);
                }
            });
            return readings;
        }

        private readonly record struct FaceBoundaryRead(BrepUnmeshedFace? Refusal, Exception? Failure);

        private BrepUnmeshedFace? CheckFaceBoundary(BrepFaceId id)
        {
            var face = body.GetFace(id);
            if (face.Loops.IsEmpty)
                return new(id.Index, null, "The face has no boundary loops.");
            var evaluator = TessellationSurfaceChart.AuthoredEvaluator(face);
            var periodic = face.Plane is null ? PeriodicFaceChart.FromSurface(face.Surface) : default;
            var bounds = face.Surface.ActiveSurfaceBounds;
            foreach (var loop in face.Loops)
            {
                for (var j = 0; j < body.GetLoop(loop).TrimCount; j++)
                {
                    var trim = body.GetLoopTrim(new(id, false), loop, j) with { IsReversed = false };
                    if (trim.Edge is not { } edge)
                        continue;
                    var modeled = body.GetEdge(edge);
                    var interval = modeled.Interval;
                    var pcurve = trim.ParameterCurve;
                    var checkAbsoluteParameter = false;
                    if (CheckAuthoredTrimRanges)
                    {
                        // The active pcurve window, including on a reversed use, is in the edge's intrinsic parameter units.
                        var slack = 1e-9 * Math.Max(1, Math.Max(interval.Length, interval.MaximumMagnitude));
                        if (!(Math.Abs(pcurve.DomainStart - interval.Min) <= slack && Math.Abs(pcurve.DomainEnd - interval.Max) <= slack))
                            return new(id.Index, edge.Index, string.Create(CultureInfo.InvariantCulture,
                                $"The UV trim spans [{pcurve.DomainStart:R}, {pcurve.DomainEnd:R}], but its edge spans [{interval.Min:R}, {interval.Max:R}]."));
                        checkAbsoluteParameter = pcurve.DomainStart != interval.Min || pcurve.DomainEnd != interval.Max;
                    }
                    var (vertices, fractions) = _edges[edge.Index];
                    var tolerance = Math.Max(10 * options!.ChordTolerance, 1e-6) + modeled.Tolerance;
                    for (var k = 0; k < vertices.Length; k++)
                    {
                        try
                        {
                            var fraction = fractions![k];
                            var coordinate = _vertices[vertices[k]];
                            var vertex = new Point3d(coordinate.X, coordinate.Y, coordinate.Z);
                            var distance = MeasureLift(body.EvaluateParameterTrim(trim, fraction), vertex);
                            if (checkAbsoluteParameter)
                            {
                                // Boundary assembly keeps the normalized lift. Also verify the native same-parameter lift when the ranges differ within slack.
                                var parameter = Math.Clamp(interval.Evaluate(fraction), pcurve.DomainStart, pcurve.DomainEnd);
                                var side = parameter == pcurve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
                                Point2d uv;
                                if (pcurve is ICurve2d planar)
                                    uv = planar.Evaluate(parameter, side);
                                else
                                {
                                    var point = pcurve.Evaluate(parameter, side);
                                    uv = new(point.X, point.Y);
                                }
                                distance = Math.Max(distance, MeasureLift(uv, vertex));
                            }
                            if (!double.IsFinite(distance) || distance > tolerance)
                                return new(id.Index, edge.Index, string.Create(CultureInfo.InvariantCulture,
                                    $"Trim sample {k} is {distance:R} model units off the edge."));
                        }
                        catch (Exception error) when (IsGeometryRefusal(error))
                        {
                            return new(id.Index, edge.Index, $"Trim sample {k} could not be evaluated. {error.Message}");
                        }
                    }
                }
            }
            return null;

            double MeasureLift(Point2d uv, Point3d vertex)
            {
                var wrapped = periodic.Wrap(uv, bounds);
                return evaluator.Evaluate(wrapped.X, wrapped.Y).OffsetFrom(vertex).Length;
            }
        }

        private static bool IsGeometryRefusal(Exception error) => error is ArithmeticException or ArgumentOutOfRangeException or NotSupportedException;
    }
}
