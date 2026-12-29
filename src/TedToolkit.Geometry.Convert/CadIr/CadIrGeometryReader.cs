// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts bounded face admission and assembly in solidcore-cadir/src/lib.rs and geometry.rs.

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.CadIr;
using static TedToolkit.Geometry.Convert.CoordinateConversion;
using static TedToolkit.Geometry.Record.CadIr.CadIrGeometryModel;

namespace TedToolkit.Geometry.Convert.CadIr;

/// <summary>One CADIR region represented as a portable B-rep in millimeters.</summary>
/// <param name="BodyId">The owning CADIR body ID.</param>
/// <param name="RegionId">The CADIR region ID.</param>
/// <param name="Record">The local geometry with its bounded edge parameters.</param>
/// <param name="FaceOrigins">The CADIR face ID for each record face, in record order.</param>
public sealed record CadIrImportedRegion(string BodyId, string RegionId, BrepRecord Record, ImmutableArray<string> FaceOrigins)
{
    /// <summary>Gets the body's rigid local-to-world placement, when authored.</summary>
    public Frame3d? Placement { get; init; }

    /// <summary>Gets each face removed during recovery and its conversion diagnostic, in removal order.</summary>
    public ImmutableArray<CadIrOmittedFace> OmittedFaces { get; init; } = [];

    /// <summary>Gets the wire edges and free vertices omitted from face shells, in authored shell and member order.</summary>
    /// <value>An empty array when the imported region contains no such shell members.</value>
    public ImmutableArray<CadIrOmittedShellMember> OmittedShellMembers { get; init; } = [];
}

/// <summary>A CADIR face that could not be converted in a recovered region.</summary>
/// <param name="FaceId">The authored CADIR face identifier.</param>
/// <param name="Message">The conversion failure that caused the face to be omitted.</param>
public sealed record CadIrOmittedFace(string FaceId, string Message);

/// <summary>Identifies the kind of lower-dimensional member omitted from a face shell.</summary>
public enum CadIrOmittedShellMemberKind
{
    /// <summary>A spatial edge declared directly as a shell member.</summary>
    WireEdge,

    /// <summary>A vertex declared directly as a shell member.</summary>
    FreeVertex,
}

/// <summary>Represents an authored shell member omitted during face import.</summary>
/// <param name="ShellId">The owning CADIR shell identifier.</param>
/// <param name="MemberId">The authored member identifier. The reader does not resolve the referenced geometry.</param>
/// <param name="Kind">The kind declared by the member.</param>
public readonly record struct CadIrOmittedShellMember(string ShellId, string MemberId, CadIrOmittedShellMemberKind Kind);

/// <summary>A CADIR region refused during geometry conversion.</summary>
/// <param name="BodyId">The owning CADIR body ID.</param>
/// <param name="RegionId">The CADIR region ID.</param>
/// <param name="Message">The reason the region could not be converted.</param>
public sealed record CadIrGeometryFailure(string BodyId, string RegionId, string Message);

/// <summary>The converted and refused CADIR geometry regions in source order.</summary>
public sealed record CadIrGeometryImport(ImmutableArray<CadIrImportedRegion> Regions, ImmutableArray<CadIrGeometryFailure> Failures);

/// <summary>Imports geometry regions from CADIR 10 and solved geometry from CADIR 11.</summary>
public static partial class CadIrGeometryReader
{
    private const int MaximumFileFaces = 5_000_000;

    /// <summary>Imports solids and sheets on supported analytic and open spline faces with bounded analytic or spline edges.</summary>
    /// <param name="utf8Json">The UTF-8 CADIR document in canonical millimeter units.</param>
    /// <param name="cancellationToken">Cancels conversion between regions and faces.</param>
    /// <returns>The converted region records and individual refusal messages.</returns>
    /// <remarks>A solid can have an outer shell and cavity shells. Faces can have a classified outer ring and inner rings or point loops.
    /// Supplied UV curves are reconstructed from the bounded spatial edges. Wire bodies are skipped.
    /// Wire edges and free vertices in face shells are listed in <see cref="CadIrImportedRegion.OmittedShellMembers"/>.
    /// Rigid body placement is returned alongside local geometry. Unsupported placements or carriers refuse their regions.</remarks>
    /// <exception cref="JsonException">The document header or geometry identity tables are invalid.</exception>
    /// <exception cref="NotSupportedException">The document's wire version or length unit is unsupported.</exception>
    /// <exception cref="OperationCanceledException">The conversion was canceled.</exception>
    public static CadIrGeometryImport ReadBodies(ReadOnlyMemory<byte> utf8Json, CancellationToken cancellationToken = default) =>
        Import(utf8Json, recoverFaces: false, cancellationToken);

    /// <summary>Imports CADIR geometry, recovering a region when specific faces fail conversion.</summary>
    /// <param name="utf8Json">The UTF-8 CADIR document in millimeters.</param>
    /// <param name="cancellationToken">Cancels conversion between regions and faces.</param>
    /// <returns>Converted regions, any omitted faces, and failures for regions that could not be recovered.</returns>
    /// <remarks>A recovered solid can contain open shells. Check <see cref="CadIrImportedRegion.OmittedFaces"/>
    /// and <see cref="CadIrImportedRegion.OmittedShellMembers"/> for geometry omitted from the source region.</remarks>
    /// <inheritdoc cref="ReadBodies" path="/exception"/>
    public static CadIrGeometryImport ReadBodiesRecoveringFaces(ReadOnlyMemory<byte> utf8Json,
        CancellationToken cancellationToken = default) => Import(utf8Json, recoverFaces: true, cancellationToken);

    private static CadIrGeometryImport Import(ReadOnlyMemory<byte> utf8Json, bool recoverFaces, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        using var document = JsonDocument.Parse(utf8Json);
        var model = new CadIrGeometryModel(document.RootElement);
        var placementExtent = new Lazy<double>(() => MeasureDocumentPlacementExtent(model.PointArena, cancellationToken));
        var accepted = ImmutableArray.CreateBuilder<CadIrImportedRegion>();
        var failures = ImmutableArray.CreateBuilder<CadIrGeometryFailure>();
        var remaining = MaximumFileFaces;
        foreach (var body in model.Bodies)
        {
            var bodyId = ReadText(body, "id");
            var kind = model.UsesInverseOwnership || body.TryGetProperty("kind", out _) ? ReadText(body, "kind") : "solid";
            if (kind == "wire")
                continue;
            foreach (var regionId in model.ReadBodyRegions(body, bodyId, cancellationToken))
            {
                cancellationToken.ThrowIfCancellationRequested();
                try
                {
                    if (model.HasUnstatedChildren(body))
                        throw new NotSupportedException($"CADIR body '{bodyId}' has unstated regions.");
                    if (kind is not ("solid" or "sheet" or "general"))
                        throw new NotSupportedException($"CADIR body kind '{kind}' has no supported face-shell representation.");
                    var placement = body.TryGetProperty("transform", out _) ? ReadPlacement(ReadArray(body, "transform")) : (Frame3d?)null;
                    var part = recoverFaces
                        ? ReadRegionRecoveringFaces(model, placementExtent, bodyId, regionId, kind, cancellationToken, ref remaining)
                        : new RegionAssembly(model, placementExtent, cancellationToken).ReadRegion(bodyId, regionId, kind, ref remaining);
                    accepted.Add(part with { Placement = placement });
                }
                catch (Exception exception) when (IsGeometryFailure(exception))
                {
                    failures.Add(new(bodyId, regionId, exception.Message));
                }
            }
        }
        return new(accepted.ToImmutable(), failures.ToImmutable());
    }

    private static bool IsGeometryFailure(Exception exception) =>
        exception is JsonException or ArgumentException or ArithmeticException or NotSupportedException;

    private static Frame3d ReadPlacement(JsonElement[] rows)
    {
        if (rows is not [var rowX, var rowY, var rowZ])
            throw new JsonException("The CADIR placement requires three affine rows.");
        var x = ReadRow(rowX);
        var y = ReadRow(rowY);
        var z = ReadRow(rowZ);
        var xAxis = new Vector3d(x[0], y[0], z[0]);
        var yAxis = new Vector3d(x[1], y[1], z[1]);
        var zAxis = new Vector3d(x[2], y[2], z[2]);
        var origin = new Point3d(x[3], y[3], z[3]);
        const double rigidTolerance = 64 * 2.220446049250313e-16;
        if (Math.Abs(xAxis.Length - 1) > rigidTolerance || Math.Abs(yAxis.Length - 1) > rigidTolerance ||
            Math.Abs(xAxis.Dot(yAxis)) > rigidTolerance ||
            !Frame3d.TryReadOrthonormalAxes(origin, xAxis, yAxis, out var frame) ||
            !(zAxis.Subtract(frame.ZAxis).Length <= rigidTolerance))
            throw new NotSupportedException("A CADIR body placement must be a proper rigid transform.");
        return frame;

        static double[] ReadRow(JsonElement row) =>
            row.ValueKind == JsonValueKind.Array && row.GetArrayLength() == 4 ? [.. row.EnumerateArray().Select(ReadNumber)] :
                throw new JsonException("A CADIR placement row requires four finite coefficients.");
    }

    private sealed partial class RegionAssembly(CadIrGeometryModel model, Lazy<double> placementExtent, CancellationToken cancellationToken,
        RegionRecovery? recovery = null)
    {
        private const int MaximumFaces = 500_000;
        private const int MaximumShells = 1024;
        private const double FrameTolerance = 1e-12;
        // SolidCore's Assembly::hold_deviation caps both solved cache fits and polyline chordal deflection.
        private const double MaximumDeclaredDeviation = 1;
        private readonly List<VertexRecord> _vertices = [];
        private readonly List<EdgeRecord> _edges = [];
        private readonly List<SurfaceBoundaryEdge> _spatial = [];
        private readonly List<LoopRecord> _loops = [];
        private readonly List<FaceRecord> _faces = [];
        private readonly List<string> _faceOrigins = [];
        private readonly Dictionary<string, int> _vertexIds = new(StringComparer.Ordinal);
        private readonly Dictionary<string, EdgeAdmission> _edgeIds = new(StringComparer.Ordinal);
        private readonly HashSet<string> _coedgeIds = new(StringComparer.Ordinal);
        private readonly Dictionary<string, (bool Collapsed, List<(string Id, string Next)> Uses)> _radialUses = new(StringComparer.Ordinal);
        private Dictionary<int, double>? _solvedFaceEdgeFits;
        private Dictionary<int, double>? _vertexDeviations;
        private double _regionTolerance;

        internal CadIrImportedRegion ReadRegion(string bodyId, string regionId, string kind, ref int remaining)
        {
            var region = model.Find("regions", regionId);
            CheckOwner(region, "body", bodyId);
            if (model.HasUnstatedChildren(region))
                throw new NotSupportedException($"CADIR region '{regionId}' has unstated shells.");
            var sourceShells = ReadArray(region, "shells");
            if (sourceShells.Length is 0 or > MaximumShells)
                throw new JsonException("The CADIR region has an empty or oversized shell list.");
            var (faceIdsByShell, omittedMembers) = PrepareRegion(sourceShells, regionId, ref remaining);
            var shells = ImmutableArray.CreateBuilder<ShellRecord>(sourceShells.Length);
            var outerOmitted = false;
            for (var i = 0; i < sourceShells.Length; i++)
            {
                var shell = ReadShell(faceIdsByShell[i]);
                if (shell is not null)
                    shells.Add(shell);
                else if (i == 0)
                    outerOmitted = true;
            }
            if (shells.Count == 0)
                throw new JsonException("The CADIR region has no readable faces.");

            ApplyDeclaredDeviations();
            var twins = MergeTwinEdges(shells);
            var closed = shells.Select(IsClosed).ToArray();
            var recovered = recovery is { HasOmissions: true };
            var solid = !recovered && (kind == "solid" ||
                kind == "general" && (model.UsesInverseOwnership || closed.Length > 1) && closed.All(value => value));
            if (solid && closed.Any(value => !value))
                throw new JsonException("The CADIR solid region has an open boundary shell.");
            foreach (var (edge, (collapsed, uses)) in _radialUses)
            {
                if ((!solid || collapsed || twins.Contains(edge)) && uses is [var boundary] &&
                    (boundary.Id == boundary.Next || recovery?.LeavesBoundary(edge, boundary.Id, boundary.Next) == true))
                    continue;
                if (uses is not [var first, var second] || first.Next != second.Id || second.Next != first.Id)
                    throw new JsonException("The CADIR edge's radial coedge ring does not match the shell.");
            }

            var recoveredCavities = recovery is { HasOmissions: true } &&
                (kind == "solid" || kind == "general" && faceIdsByShell.Length > 1 &&
                    WereShellsClosedBeforeRecovery(faceIdsByShell, closed, recovery, twins));
            var regions = solid
                ? StepGeometryReader.CreateSolidRegions(shells.Count)
                : StepGeometryReader.CreateModelRegions(closed, recoveredCavities);
            if (recoveredCavities && outerOmitted && regions.Length > 1)
                regions = regions.SetItem(1, regions[1] with { IsVoid = true });
            var record = new BrepRecord(BrepRecord.CurrentVersion, [.. _vertices], [.. _edges], [.. _loops], [.. _faces],
                shells.ToImmutable(), regions)
            {
                Tolerance = _regionTolerance,
            };
            var body = BrepConverter.ReadUnorientedKernel(record, validateTopology: true);
            if (solid && !body.IsManifoldSolid)
                throw new JsonException("The CADIR region does not close as a manifold solid.");
            for (var i = 0; i < shells.Count; i++)
            {
                if (!closed[i])
                    continue;
                var inside = solid ? regions[1].Shells[i] : new ShellUseRecord(i, true);
                var isolated = shells.Count == 1 ? body : BrepConverter.ToKernel(record.CopyShellAsMaterial(inside));
                var cavity = solid && i > 0 || recoveredCavities && (i > 0 || outerOmitted);
                var reverse = cavity ? BrepVolumeSign.Positive : BrepVolumeSign.Negative;
                if (isolated.GetCertifiedVolumeSign() == reverse)
                    shells[i] = shells[i] with { Faces = [.. shells[i].Faces.Select(side => side with { IsReversed = !side.IsReversed })] };
            }
            record = record with { Shells = shells.ToImmutable() };
            return new(bodyId, regionId, record, [.. _faceOrigins]) { OmittedShellMembers = omittedMembers };
        }

        private bool IsClosed(ShellRecord shell)
        {
            var counts = new Dictionary<int, int>();
            foreach (var side in shell.Faces)
                foreach (var loop in _faces[side.Face].Loops)
                    foreach (var trim in _loops[loop].Trims)
                        if (trim.Edge is int edge)
                            counts[edge] = counts.GetValueOrDefault(edge) + 1;
            return counts.Count != 0 && counts.Values.All(count => count == 2);
        }

        private ShellRecord? ReadShell(List<string> faceIds)
        {
            var sides = ImmutableArray.CreateBuilder<FaceUseRecord>(faceIds.Count);
            foreach (var faceId in faceIds)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (recovery?.Omits(faceId) == true)
                    continue;
                var face = model.Find("faces", faceId);
                try
                {
                    var (boundary, solvedFit) = ReadFace(faceId, face);
                    if (solvedFit > 0)
                        RecordSolvedFaceFit(boundary, solvedFit);
                }
                catch (Exception error) when (recovery is not null && IsGeometryFailure(error))
                {
                    throw new FaceReadException(faceId, error);
                }
                sides.Add(new(_faces.Count - 1, _faces[^1].FirstSideIsReversed));
            }
            return sides.Count == 0 ? null : new(sides.ToImmutable(), []);
        }

        private (FaceBoundary[] Boundary, double SolvedFit) ReadFace(string id, JsonElement face)
        {
            var carrier = model.Find("surfaces", ReadText(face, "surface"));
            var geometry = model.ReadCarrierGeometry(carrier);
            var loopIds = ReadLoopIds(model, face, id, out var classification);
            var boundary = loopIds.Select(loopId => ReadBoundary(loopId, id)).ToArray();
            var rings = boundary.Where(loop => loop.Ring is not null).Select(loop => loop.Ring!).ToArray();
            var pointLoops = boundary.Where(loop => loop.Vertex.HasValue).Select(loop => loop.Vertex!.Value).ToArray();
            var originalTolerance = ReadOptionalTolerance(face);
            var tolerance = Math.Max(_regionTolerance, originalTolerance);
            var spatial = rings.Select(uses => (IReadOnlyList<SurfaceBoundaryEdge>)uses.Select(use =>
                _spatial[use.Edge] with { IsReversed = use.IsReversed }).ToArray()).ToArray();
            var kind = ReadText(geometry, "kind");
            var solvedFit = 0d;
            if (kind == "procedural" && TryReadSolvedCache(geometry, "procedural_surfaces", out var cached, out solvedFit))
            {
                if (boundary.Length > 0 && solvedFit > MaximumDeclaredDeviation)
                    throw new JsonException($"CADIR face '{id}': its solved cache has a declared fit of {solvedFit} mm, more than an edge's tolerance holds.");
                geometry = cached;
                kind = ReadText(geometry, "kind");
                originalTolerance = Math.Max(originalTolerance, solvedFit);
                tolerance = Math.Max(tolerance, solvedFit);
            }
            LinearExtrusionSurfaceRecord? linearSweep = null;
            ISurface3d surface;
            bool reversesNormal;
            if (kind == "procedural")
            {
                (surface, linearSweep, reversesNormal, var directrixFit) = ReadProceduralSurface(geometry, id, spatial, tolerance);
                if (directrixFit > 0)
                    originalTolerance = tolerance;
            }
            else
                (surface, reversesNormal, _) = ReadSurface(geometry, id, PlacementFitFor(kind, default), tolerance);
            if (surface is ConeSurface3d cone && TryFlattenCone(cone, spatial, pointLoops, tolerance, out var flatCone, out var coneReversesNormal))
            {
                surface = flatCone;
                reversesNormal ^= coneReversesNormal;
            }
            var firstSideIsReversed = Reversed(face) ^ reversesNormal;
            if (rings.Length == 0 && surface is SphereSurface3d sphere)
            {
                ReadWholeSphere(id, sphere, pointLoops, firstSideIsReversed, originalTolerance, tolerance);
                return (boundary, solvedFit);
            }
            if (rings.Length == 0 || (classification == "classified" && boundary[0].Ring is null))
                throw new NotSupportedException($"CADIR face '{id}' requires an outer coedge ring.");
            if (rings is [var rim] && pointLoops is [var pole] &&
                TryReadCirclePoleCap(id, surface, rim, pole, firstSideIsReversed, originalTolerance, tolerance))
                return (boundary, solvedFit);
            if (rings is [[var firstRim], [var secondRim]] && pointLoops.Length == 0 &&
                TryReadCircularBand(id, surface, firstRim, secondRim, firstSideIsReversed, originalTolerance, tolerance))
                return (boundary, solvedFit);
            if (surface is BSplineSurface splineSurface)
            {
                var aligned = AlignSplineBoundary(splineSurface, spatial, tolerance);
                if (linearSweep is not null && aligned.DomainU.Start != splineSurface.DomainU.Start)
                    linearSweep = AlignSweepDirectrix(linearSweep, aligned.DomainU.Start);
                surface = aligned;
            }
            if (!SurfaceBoundaryExtent.TryMeasure(surface, spatial, tolerance, out var bounds))
                throw new JsonException($"CADIR face '{id}' has no two-dimensional extent.");
            var wound = (surface is CylinderSurface3d or ConeSurface3d) && bounds.Width > SurfaceSplineForm.MaximumSingleTurn;
            var analyticForm = FormAnalyticSurface(surface, bounds, tolerance, wound);
            var support = (ISurface3d?)analyticForm?.Spline ?? surface;
            bounds = analyticForm?.ModeledDomain ?? bounds;
            var firstLoop = _loops.Count;
            LoopRecord[]? unwrapped = null;
            if (wound && !BrepConverter.TryRecoverWoundParameterLoops(analyticForm!, _edges, rings, out unwrapped, tolerance))
                throw new JsonException($"The CADIR face '{id}' cannot be placed in an unwrapped parameter chart.");
            for (var i = 0; i < rings.Length; i++)
            {
                var loopRecord = unwrapped?[i];
                if (loopRecord is null &&
                    !BrepConverter.TryRecoverFittedParameterLoop(support, _edges, rings[i], out loopRecord, tolerance, bounds))
                    throw new JsonException($"The boundary of CADIR face '{id}' does not lift from its support.");
                if (support is BSplineSurface spline)
                    loopRecord = StepGeometryReader.JoinPoleTrims(spline, loopRecord, _edges);
                // A face loop in reverse sense is authored around the opposite side of its natural chart.
                if (firstSideIsReversed)
                    loopRecord = new([.. loopRecord.Trims.Reverse().Select(use => use with { IsReversed = !use.IsReversed })]);
                _loops.Add(loopRecord);
            }
            if (pointLoops.Length > 0)
            {
                var projector = new SurfaceProjector(support);
                foreach (var vertex in pointLoops)
                {
                    var point = _vertices[vertex];
                    if (!projector.TryProject(Read(point.Point), out _, Math.Max(tolerance, point.Tolerance), bounds.Midpoint))
                        throw new JsonException($"A CADIR point loop on face '{id}' lies off its support.");
                    _loops.Add(LoopRecord.FromVertex(vertex));
                }
            }
            var domain = new FaceDomainRecord(bounds.Min.X, bounds.Min.Y, bounds.Max.X, bounds.Max.Y);
            var indices = Enumerable.Range(firstLoop, _loops.Count - firstLoop);
            ImmutableArray<int> loops;
            if (classification == "unspecified" && rings.Length > 1)
            {
                var outer = FindOuterRing(firstLoop, rings.Length, id);
                loops = [outer, .. indices.Where(index => index != outer)];
            }
            else
                loops = [.. indices];
            var record = surface switch
            {
                PlanarSurface3d plane => FaceRecord.FromPlane(SurfaceConverter.WritePlane(plane), domain, loops, firstSideIsReversed),
                BSplineSurface spline => new FaceRecord(SurfaceConverter.WriteSpline(spline), loops, firstSideIsReversed, null)
                {
                    ModeledDomain = domain,
                    SurfaceLabel = linearSweep is null ? null : linearSweep with { AnalyticDomain = domain },
                },
                _ => BrepConverter.CreateAnalyticFace(analyticForm!, loops, firstSideIsReversed),
            };
            _faces.Add(record with { Tolerance = originalTolerance });
            _faceOrigins.Add(id);
            return (boundary, solvedFit);
        }

        private void RecordSolvedFaceFit(FaceBoundary[] boundary, double fit)
        {
            foreach (var loop in boundary)
            {
                if (loop.Ring is { } uses)
                {
                    var edges = _solvedFaceEdgeFits ??= [];
                    foreach (var use in uses)
                        edges[use.Edge] = Math.Max(edges.GetValueOrDefault(use.Edge), fit);
                }
                else if (loop.Vertex is int vertex)
                    RecordVertexDeviation(vertex, fit);
            }
        }

        private void RecordVertexDeviation(int vertex, double deviation)
        {
            var vertices = _vertexDeviations ??= [];
            vertices[vertex] = Math.Max(vertices.GetValueOrDefault(vertex), deviation);
        }

        private void ApplyDeclaredDeviations()
        {
            // Commit only authored incidences before twin edges are merged, once every face has
            // passed its ordinary lift checks. Generated seams and poles did not supply these bounds.
            if (_solvedFaceEdgeFits is { } edges)
                foreach (var (index, fit) in edges)
                {
                    var edge = _edges[index];
                    _edges[index] = edge with { Tolerance = Math.Max(edge.Tolerance, fit) };
                    if (edge.StartVertex is int start)
                        HoldVertexDeviation(start, fit);
                    if (edge.EndVertex is int end)
                        HoldVertexDeviation(end, fit);
                }
            if (_vertexDeviations is { } vertices)
                foreach (var (index, deviation) in vertices)
                    HoldVertexDeviation(index, deviation);

            void HoldVertexDeviation(int index, double deviation)
            {
                var point = _vertices[index];
                _vertices[index] = point with { Tolerance = Math.Max(point.Tolerance, deviation) };
            }
        }

        private readonly record struct FaceBoundary(ParameterLoopUse[]? Ring, int? Vertex);

        private FaceBoundary ReadBoundary(string id, string face)
        {
            var loop = model.Find("loops", id);
            CheckOwner(loop, "face", face);
            var boundary = ReadObject(loop, "boundary");
            var kind = ReadText(boundary, "kind");
            if (kind == "vertex")
                return new(null, ReadVertex(ReadText(boundary, "vertex")));
            if (kind != "ring")
                throw new NotSupportedException($"CADIR loop '{id}' requires a coedge ring or a point.");
            var coedges = ReadArray(boundary, "coedges");
            if (coedges.Length == 0 || coedges.Length > SurfaceParameterCurves.MaximumBoundaryUses)
                throw new JsonException($"CADIR loop '{id}' has an unsupported number of sides.");
            var uses = new List<ParameterLoopUse>(coedges.Length);
            var poles = new List<(int Position, int Vertex)>();
            var anchors = ReadOptionalArray(boundary, "vertex_uses");
            var positions = anchors.Length == 0 ? null : new Dictionary<string, int>(coedges.Length, StringComparer.Ordinal);
            foreach (var item in coedges)
            {
                var edgeUseId = ReadText(item);
                if (!_coedgeIds.Add(edgeUseId))
                    throw new JsonException($"The CADIR region repeats coedge '{edgeUseId}'.");
                var coedge = model.Find("coedges", edgeUseId);
                CheckOwner(coedge, "owner_loop", id);
                if (coedge.TryGetProperty("use_curve", out _))
                    throw new NotSupportedException($"CADIR coedge '{edgeUseId}' has a separate spatial carrier.");
                var edgeId = ReadText(coedge, "edge");
                var admission = ReadEdge(edgeId);
                // The wire sense follows the carrier even when its two vertex slots are exchanged.
                var reversed = Reversed(coedge);
                if (admission.Edge is int edge)
                {
                    positions?.Add(edgeUseId, uses.Count);
                    uses.Add(new(edge, reversed, EdgeTolerance: _edges[edge].Tolerance));
                }
                else
                {
                    var precedingPosition = uses.Count - 1;
                    positions?.Add(edgeUseId, precedingPosition);
                    poles.Add((precedingPosition, admission.Vertex!.Value));
                }
                if (!_radialUses.TryGetValue(edgeId, out var neighbors))
                    _radialUses.Add(edgeId, neighbors = (admission.Vertex.HasValue, []));
                neighbors.Uses.Add((edgeUseId, ReadText(coedge, "radial_next")));
            }
            if (uses.Count == 0)
            {
                var vertex = poles[0].Vertex;
                if (poles.Any(pole => pole.Vertex != vertex))
                    throw new JsonException($"CADIR loop '{id}' collapses to multiple vertices.");
                foreach (var anchor in anchors)
                    if (!positions!.ContainsKey(ReadText(anchor, "after")) || ReadVertex(ReadText(anchor, "vertex")) != vertex)
                        throw new JsonException($"A CADIR vertex use on collapsed loop '{id}' lies outside its vertex.");
                return new(null, vertex);
            }
            foreach (var pole in poles)
                if (!IsJunction(uses, pole.Position, pole.Vertex))
                    throw new JsonException($"A collapsed CADIR edge on loop '{id}' is outside its coedge junction.");
            if (positions is not null)
                ValidateAnchoredVertices(id, uses, positions, anchors);
            return new([.. uses], null);
        }

        private void ValidateAnchoredVertices(string id, List<ParameterLoopUse> uses, Dictionary<string, int> positions, JsonElement[] anchors)
        {
            var seen = new HashSet<(int EdgeUse, int Vertex)>();
            foreach (var anchor in anchors)
            {
                if (!positions.TryGetValue(ReadText(anchor, "after"), out var position))
                    throw new JsonException($"A CADIR vertex use on loop '{id}' references a coedge outside its ring.");
                var vertex = ReadVertex(ReadText(anchor, "vertex"));
                if (position < 0)
                    position = uses.Count - 1;
                if (!IsJunction(uses, position, vertex) || !seen.Add((position, vertex)))
                    throw new JsonException($"A CADIR vertex use on loop '{id}' does not identify a unique coedge junction.");
            }
        }

        private bool IsJunction(List<ParameterLoopUse> uses, int position, int vertex)
        {
            if (position < 0)
                position = uses.Count - 1;
            var before = uses[position];
            var after = uses[(position + 1) % uses.Count];
            var end = before.IsReversed ? _edges[before.Edge].StartVertex : _edges[before.Edge].EndVertex;
            var start = after.IsReversed ? _edges[after.Edge].EndVertex : _edges[after.Edge].StartVertex;
            return end == vertex && start == vertex;
        }

        private readonly record struct EdgeAdmission(int? Edge, int? Vertex);

        private EdgeAdmission ReadEdge(string id)
        {
            if (_edgeIds.TryGetValue(id, out var existing))
                return existing;
            var edge = model.Find("edges", id);
            var (startId, endId) = model.ReadEdgeEnds(edge);
            var vertexStart = ReadVertex(startId);
            var vertexEnd = ReadVertex(endId);
            if (_collapsedEdges.Contains(id))
            {
                if (vertexStart != vertexEnd)
                    throw new JsonException($"Collapsed CADIR edge '{id}' has distinct endpoint positions.");
                var pole = new EdgeAdmission(null, vertexStart);
                _edgeIds.Add(id, pole);
                return pole;
            }
            var carrier = ReadObject(edge, "carrier");
            var curve = model.Find("curves", ReadText(carrier, "curve"));
            var geometry = model.ReadCarrierGeometry(curve);
            var fitTolerance = 0d;
            var kind = ReadText(geometry, "kind");
            if (kind == "procedural")
            {
                if (!TryReadSolvedCache(geometry, "procedural_curves", out var cached, out fitTolerance))
                    throw new NotSupportedException($"CADIR edge '{id}' requires a solved curve cache.");
                if (fitTolerance > MaximumDeclaredDeviation)
                    throw new JsonException($"CADIR edge '{id}': its solved cache has a declared fit of {fitTolerance} mm, more than an edge's tolerance holds.");
                geometry = cached;
                kind = ReadText(geometry, "kind");
            }
            var firstVertex = Read(_vertices[vertexStart].Point);
            var secondVertex = Read(_vertices[vertexEnd].Point);
            var authoredTolerance = ReadOptionalTolerance(edge);
            var fit = PlacementFitFor(kind, new(model.Tolerance, Math.Max(Norm(firstVertex), Norm(secondVertex))));
            CurveCarrier carried;
            bool? withVertexOrder = null;
            if (carrier.TryGetProperty("param_range", out _))
                carried = ReadCurve(geometry, ReadEdgeRange(carrier, id), id, fit);
            else if (kind == "line")
                (carried, withVertexOrder) = BindDirectLine(geometry, firstVertex, secondVertex, id);
            else
            {
                carried = ReadImplicitCarrier(geometry, firstVertex, secondVertex, id, fit, _regionTolerance);
                if (carried.NativeLine is { } line)
                    (carried, withVertexOrder) = BindPlacedLine(carried, line, firstVertex, secondVertex, id);
            }
            if (withVertexOrder is false)
                (vertexStart, vertexEnd) = (vertexEnd, vertexStart);
            if (carried.Deviation > MaximumDeclaredDeviation)
                throw new JsonException($"CADIR edge '{id}': its polyline has a chordal deflection of {carried.Deviation} mm, more than an edge's tolerance holds.");
            var declaredDeviation = Math.Max(fitTolerance, carried.Deviation);
            var tolerance = Math.Max(authoredTolerance, declaredDeviation);
            var modeled = carried.Curve;
            var (from, to) = (carried.Interval.Min, carried.Interval.Max);
            var start = modeled.Evaluate(from, SplineKnotSide.Right);
            var end = modeled.Evaluate(to, SplineKnotSide.Left);
            if (!start.IsFinite || !end.IsFinite)
                throw new JsonException($"CADIR edge '{id}' has an unrepresentable endpoint.");
            if (!Near(start, vertexStart) || !Near(end, vertexEnd))
            {
                if (withVertexOrder.HasValue || !Near(start, vertexEnd) || !Near(end, vertexStart))
                    throw new JsonException($"CADIR edge '{id}' has an endpoint off its bounded curve.");
                (vertexStart, vertexEnd) = (vertexEnd, vertexStart);
            }

            var index = _edges.Count;
            _edges.Add(new(BrepConverter.WriteCurve(modeled), from, to, vertexStart, vertexEnd, false, null)
            {
                Tolerance = tolerance,
            });
            _spatial.Add(new(modeled, new(from, to)));
            var result = new EdgeAdmission(index, null);
            _edgeIds.Add(id, result);
            if (declaredDeviation > 0)
            {
                RecordVertexDeviation(vertexStart, declaredDeviation);
                RecordVertexDeviation(vertexEnd, declaredDeviation);
            }
            return result;

            bool Near(Point3d point, int vertex)
            {
                var candidate = _vertices[vertex];
                return point.OffsetFrom(Read(candidate.Point)).Length <= Math.Max(_regionTolerance, tolerance + candidate.Tolerance);
            }
        }

        private static ParameterInterval ReadEdgeRange(JsonElement carrier, string id)
        {
            if (ReadArray(carrier, "param_range") is not [var first, var last])
                throw new JsonException($"CADIR edge '{id}' has an invalid parameter interval.");
            var from = ReadNumber(first);
            var to = ReadNumber(last);
            if (!(to > from && double.IsFinite(to - from)))
                throw new JsonException($"CADIR edge '{id}' has an empty or nonfinite parameter interval.");
            return new(from, to);
        }

        private CurveCarrier ReadCurve(JsonElement geometry, ParameterInterval interval, string edge, CarrierFit fit,
            int depth = 0, double deviationScale = 1)
        {
            var kind = ReadText(geometry, "kind");
            if (kind == "nurbs")
            {
                var (spline, periodic) = ReadSplineCarrier(geometry);
                if (periodic)
                    (spline, interval) = PlacePeriodicEdge(spline, interval, edge);
                if (interval.Min < spline.DomainStart || interval.Max > spline.DomainEnd)
                    throw new JsonException($"The interval for CADIR spline edge '{edge}' is outside its knots.");
                return new(spline, interval, 0, 0);
            }
            if (kind == "line")
                return ReadBoundedLine(geometry, interval, edge, fit, placed: depth != 0);
            if (kind is "parabola" or "hyperbola")
                return ReadBoundedOpenConic(geometry, kind, interval, placed: depth != 0);
            if (kind != "transformed")
                return new(ReadCurveShape(geometry, kind, interval, edge), interval, ReadCurveDeviation(geometry, deviationScale), 0);

            var placement = ReadCarrierPlacement(geometry, depth);
            // SolidCore accumulates the placement scales outermost first and then multiplies the terminal deflection.
            var inner = ReadCurve(ReadObject(geometry, "basis"), interval, edge, fit.Through(placement), depth + 1,
                deviationScale * placement.Scale);
            return PlaceCurve(inner, placement, fit, deviationInModelSpace: true);
        }

        private static CurveCarrier ReadBoundedLine(JsonElement geometry, ParameterInterval interval, string edge,
            CarrierFit fit, bool placed)
        {
            var direction = ReadDirection(geometry, "direction");
            var origin = Read(ReadCoordinate(geometry, "origin"));
            var start = origin.Along(direction, interval.Min);
            var end = origin.Along(direction, interval.Max);
            var spline = BoundedLine(start, end, interval, edge);
            if (!placed)
                return new(spline, interval, 0, 0);

            var native = RepresentedLine(origin, direction);
            return new(spline, interval, 0, native.Measure(fit.Reach).DirectionRoundoff, native);
        }

        private static BSplineCurve BoundedLine(Point3d start, Point3d end, ParameterInterval interval, string edge)
        {
            if (!start.IsFinite || !end.IsFinite || start == end)
                throw new JsonException($"CADIR edge '{edge}' has an unrepresentable bounded line.");
            return new(1, [start, end], [interval.Min, interval.Min, interval.Max, interval.Max]);
        }

        private static NativeLineBasis RepresentedLine(Point3d origin, Vector3d direction) =>
            new(origin, new(origin.X + direction.X, origin.Y + direction.Y, origin.Z + direction.Z));

        private static CurveCarrier ReadBoundedOpenConic(JsonElement geometry, string kind, ParameterInterval interval, bool placed)
        {
            var parabola = kind == "parabola";
            var frame = ReadAxialFrame(geometry, parabola ? "vertex" : "center", "major_direction");
            var spline = parabola
                ? new Parabola3d(frame, ReadNumber(Get(geometry, "focal_distance"))).ToBSplineCurve(interval)
                : new Hyperbola3d(frame, ReadNumber(Get(geometry, "major_radius")),
                    ReadNumber(Get(geometry, "minor_radius")), interval).ToBSplineCurve();
            return new(spline, interval, 0, 0, NativeOpenConicOrigin: placed ? frame.Origin : null);
        }

        private static ICurve3d ReadCurveShape(JsonElement geometry, string kind, ParameterInterval interval, string edge)
        {
            if (kind == "polyline")
                return ReadPolyline(geometry, interval, edge);
            if (kind is not ("circle" or "ellipse"))
                throw new NotSupportedException($"CADIR edge '{edge}' has an unsupported '{kind}' curve carrier.");
            if (!(interval.Length <= Math.Tau * (1 + 1e-12)))
                throw new JsonException($"CADIR conic edge '{edge}' exceeds one turn.");

            var frame = ReadAxialFrame(geometry, "center", kind == "circle" ? "ref_direction" : "major_direction");
            if (kind == "circle")
            {
                var radius = ReadNumber(Get(geometry, "radius"));
                if (!(radius > 0))
                    throw new JsonException($"CADIR circle edge '{edge}' requires a positive radius.");
                return new Circle3d(frame, radius);
            }
            var major = ReadNumber(Get(geometry, "major_radius"));
            var minor = ReadNumber(Get(geometry, "minor_radius"));
            if (!(major >= minor && minor > 0))
                throw new JsonException($"CADIR ellipse edge '{edge}' requires ordered positive radii.");
            return new Ellipse3d(frame, major, minor);
        }

        private static double ReadCurveDeviation(JsonElement geometry, double scale = 1)
        {
            if (ReadText(geometry, "kind") != "polyline")
                return 0;
            var deflection = ReadNumber(Get(geometry, "chordal_deflection"));
            if (deflection < 0)
                throw new JsonException("A CADIR polyline's chordal deflection must be nonnegative.");
            return deflection == 0 ? 0 : scale * deflection;
        }

        private static BSplineCurve ReadPolyline(JsonElement geometry, ParameterInterval? interval, string edge)
        {
            var samples = ReadObject(geometry, "samples");
            var (points, parameters) = ReadText(samples, "kind") switch
            {
                "unparameterized" => ReadUnparameterized(samples),
                "parameterized" => ReadParameterized(samples),
                _ => throw new JsonException($"CADIR polyline edge '{edge}' has unknown sample rows."),
            };
            if (points.Length < 2)
                throw new JsonException($"CADIR polyline edge '{edge}' requires at least two samples.");
            if (parameters[0] > parameters[^1])
            {
                Array.Reverse(parameters);
                Array.Reverse(points);
            }
            for (var i = 1; i < parameters.Length; i++)
                if (!(parameters[i] > parameters[i - 1]))
                    throw new JsonException($"CADIR polyline edge '{edge}' requires strictly monotonic sample parameters.");
            if (interval is { } range && (range.Min < parameters[0] || range.Max > parameters[^1]))
                throw new JsonException($"The interval for CADIR polyline edge '{edge}' is outside its samples.");

            return new(1, points, [parameters[0], .. parameters, parameters[^1]]);

            static (Point3d[], double[]) ReadUnparameterized(JsonElement samples)
            {
                var points = ReadArray(samples, "points").Select(point => Read(ReadCoordinate(point))).ToArray();
                return (points, [.. Enumerable.Range(0, points.Length).Select(i => (double)i)]);
            }

            static (Point3d[], double[]) ReadParameterized(JsonElement samples)
            {
                var rows = ReadArray(samples, "vertices");
                return ([.. rows.Select(row => Read(ReadCoordinate(row, "point")))],
                    [.. rows.Select(row => ReadNumber(Get(row, "parameter")))]);
            }
        }

        private (BSplineCurve Curve, bool Periodic) ReadSplineCarrier(JsonElement geometry)
        {
            var degree = ReadDegree(geometry, "degree");
            var periodic = ReadFlag(Get(geometry, "periodic"));
            var knots = ReadArray(geometry, "knots").Select(ReadNumber).ToArray();
            var poles = ReadObject(geometry, "poles");
            var (points, weights) = ReadSplinePoles(ReadText(poles, model.UsesInverseOwnership ? "kind" : "form"), ReadArray(poles, "points"));
            var spline = BSplineCurve.CreateUnclamped(degree, points, knots, weights);
            return (spline.Extract(new(spline.DomainStart, spline.DomainEnd)), periodic);
        }

        private static (BSplineCurve Curve, ParameterInterval Interval) PlacePeriodicEdge(BSplineCurve curve, ParameterInterval interval, string edge)
        {
            var a = curve.DomainStart;
            var b = curve.DomainEnd;
            var period = b - a;
            var epsilon = 1e-9 * period;
            if (!(interval.Length <= period + epsilon))
                throw new JsonException($"CADIR edge '{edge}' is longer than its periodic spline's period.");

            var turns = Math.Floor((interval.Min - a) / period);
            var first = Math.FusedMultiplyAdd(-turns, period, interval.Min);
            var last = Math.FusedMultiplyAdd(-turns, period, interval.Max);
            if (b - first <= epsilon && last > b)
                (first, last) = (a, last - period);
            if (first - a <= epsilon)
                first = a;
            if (last <= b + epsilon)
                last = Math.Min(last, b);
            else
            {
                try
                {
                    curve = curve.MoveSeam(first);
                }
                catch (InvalidOperationException exception)
                {
                    throw new JsonException($"CADIR periodic spline edge '{edge}' has an open seam.", exception);
                }
            }
            if (!(Math.Min(last, curve.DomainEnd) > first && first >= curve.DomainStart && last <= curve.DomainEnd + epsilon))
                throw new JsonException($"CADIR edge '{edge}' has no representable interval on its periodic spline.");
            return (curve, new(first, Math.Min(last, curve.DomainEnd)));
        }

        private int ReadVertex(string id)
        {
            id = FindJoinedVertex(id);
            if (_vertexIds.TryGetValue(id, out var existing))
                return existing;
            var vertex = model.Find("vertices", id);
            var carrier = model.Find("points", ReadText(vertex, "point"));
            var index = _vertices.Count;
            _vertices.Add(new(ReadCoordinate(carrier, "position"), null) { Tolerance = ReadOptionalTolerance(vertex) });
            _vertexIds.Add(id, index);
            return index;
        }

        private (ISurface3d Surface, bool ReversesNormal, double Roundoff) ReadSurface(JsonElement geometry, string face,
            CarrierFit fit, double surfaceTolerance, int depth = 0)
        {
            var kind = ReadText(geometry, "kind");
            if (kind == "transformed")
            {
                var placement = ReadCarrierPlacement(geometry, depth);
                var inner = ReadSurface(ReadObject(geometry, "basis"), face, fit.Through(placement),
                    surfaceTolerance * placement.InverseScaleAllowance, depth + 1);
                var placed = placement.Place(inner.Surface);
                return (placed, inner.ReversesNormal, placement.Certify(SurfaceReach(placed, fit), inner.Roundoff, fit.Tolerance));
            }
            if (kind == "plane")
                return (ReadPlane(geometry), false, 0);
            if (kind != "nurbs")
            {
                var result = ReadAnalyticSurface(geometry, kind, face);
                return (result.Surface, result.ReversesNormal, 0);
            }
            var periodicU = ReadFlag(Get(geometry, "u_periodic"));
            var periodicV = ReadFlag(Get(geometry, "v_periodic"));
            var degreeU = ReadDegree(geometry, "u_degree");
            var degreeV = ReadDegree(geometry, "v_degree");
            var knotsU = ReadArray(geometry, "u_knots").Select(ReadNumber).ToArray();
            var knotsV = ReadArray(geometry, "v_knots").Select(ReadNumber).ToArray();
            var poles = ReadObject(geometry, "poles");
            var rows = ReadArray(poles, "rows");
            var countV = knotsV.Length - degreeV - 1;
            if (rows.Length != knotsU.Length - degreeU - 1 ||
                rows.Any(row => row.ValueKind != JsonValueKind.Array || row.GetArrayLength() != countV))
                throw new JsonException($"The CADIR face '{face}' has inconsistent spline grid dimensions.");
            var (points, weights) = ReadSplinePoles(ReadText(poles, model.UsesInverseOwnership ? "kind" : "form"),
                rows.SelectMany(row => row.EnumerateArray()).ToArray());
            var reversed = geometry.TryGetProperty("normal_reversed", out var sense) && ReadFlag(sense);
            var spline = BSplineSurface.CreateUnclamped(degreeU, degreeV, points, knotsU, knotsV, weights);
            var clamped = spline.Extract(new(spline.DomainU.Start, spline.DomainV.Start, spline.DomainU.End, spline.DomainV.End));
            if (periodicU || periodicV)
            {
                // Seam repair still uses the local face or cache tolerance in this basis.
                clamped = clamped.RepairPeriodicBoundary(surfaceTolerance);
                var closed = SplineClosure.GetClosedAxes(clamped);
                if ((periodicU && !closed.U) || (periodicV && !closed.V))
                    throw new NotSupportedException($"A declared periodic axis of CADIR face '{face}' does not close.");
            }
            return (clamped, reversed, 0);
        }

        private static (Point3d[] Points, double[] Weights) ReadSplinePoles(string form, JsonElement[] rows) => form switch
        {
            "polynomial" => (rows.Select(row => Read(ReadCoordinate(row))).ToArray(), []),
            "rational" => (rows.Select(row => Read(ReadCoordinate(row, "point"))).ToArray(),
                rows.Select(row => ReadNumber(Get(row, "weight"))).ToArray()),
            _ => throw new JsonException($"The CADIR spline pole form '{form}' is unsupported."),
        };

        private static int ReadDegree(JsonElement geometry, string field)
        {
            var value = Get(geometry, field);
            return value.ValueKind == JsonValueKind.Number && value.TryGetInt32(out var degree) && degree >= 1
                ? degree : throw new JsonException($"The CADIR spline '{field}' must be a positive integer.");
        }

        private static bool ReadFlag(JsonElement value) => value.ValueKind switch
        {
            JsonValueKind.True => true,
            JsonValueKind.False => false,
            _ => throw new JsonException("A CADIR spline flag must be a boolean."),
        };

        private static PlanarSurface3d ReadPlane(JsonElement geometry)
        {
            var u = ReadDirection(geometry, "u_axis");
            var normal = ReadDirection(geometry, "normal");
            if (Math.Abs(u.Dot(normal)) > FrameTolerance)
                throw new JsonException("The CADIR plane frame is not orthogonal.");
            return new(Read(ReadCoordinate(geometry, "origin")), u, normal.Cross(u));
        }

        private static Vector3d ReadDirection(JsonElement geometry, string field)
        {
            var direction = ReadVector(ReadCoordinate(geometry, field));
            return Math.Abs(direction.Length - 1) <= FrameTolerance ? direction :
                throw new JsonException($"The CADIR '{field}' vector is not unit length.");
        }

        private static bool Reversed(JsonElement entity) => ReadText(entity, "sense") switch
        {
            "forward" => false,
            "reversed" => true,
            var value => throw new JsonException($"CADIR sense '{value}' is invalid."),
        };

        private static void CheckOwner(JsonElement entity, string property, string expected)
        {
            if (ReadText(entity, property) != expected)
                throw new JsonException($"CADIR entity '{ReadText(entity, "id")}' disagrees with its owning {property}.");
        }
    }
}
