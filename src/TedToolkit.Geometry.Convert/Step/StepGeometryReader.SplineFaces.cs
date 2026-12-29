// Adapts spline face assembly and occurrence-specific knot repair in SolidCore's
// solidcore-step/src/topology.rs and assembly.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    /// <summary>Reads a STEP face on a tensor-product spline as a B-rep.</summary>
    /// <param name="id">The ADVANCED_FACE or FACE_SURFACE instance ID.</param>
    /// <returns>The face with edge occurrences and UV trims in the modeled edge parameters.</returns>
    /// <remarks>
    /// A bounded authored trim is aligned by an affine parameter map and checked at sampled stations.
    /// On an open support a trim can be moved onto its knot rectangle within the representation uncertainty.
    /// A distant authored trim with controls inside that rectangle can be retraced from a matching endpoint.
    /// On a closed support adjacent trims determine which chart branch each authored seam occurrence uses.
    /// Two clamped end lines within the representation uncertainty can be joined to make the chart periodic.
    /// Two oppositely winding rims on a singly closed support are joined at its knot boundary.
    /// A clamped side that narrows to a point within the representation uncertainty can be made exactly singular.
    /// A single rim that winds toward a collapsed isocurve is joined to its pole at the same knot boundary.
    /// A seam slit on a support closed in U and collapsed at both V ends is completed to a closed shell.
    /// A closed U chart can start at an authored seam or in a gap left by the bounded face.
    /// Missing trims are recovered from the spatial edges.
    /// </remarks>
    /// <exception cref="StepGeometryException">The face, its topology, or an authored or fitted trim is invalid.</exception>
    /// <exception cref="NotSupportedException">A face, support, edge, or parameter curve kind is unsupported.</exception>
    public BrepRecord ReadSplineFace(ulong id) => AssembleSplineSheet(id, [id]);

    /// <summary>Reads an open STEP shell of spline faces, retaining vertices and edges shared by STEP instance ID.</summary>
    /// <param name="id">The OPEN_SHELL instance ID.</param>
    /// <returns>The B-rep with a separate repaired or recovered trim for each face use of an edge.</returns>
    /// <remarks>
    /// Seam cuts on a shared rim are carried through to adjacent face occurrences.
    /// A shell with closed edge incidence separates two regions.
    /// </remarks>
    /// <exception cref="StepGeometryException">The shell, a face, or a trim is invalid.</exception>
    /// <exception cref="NotSupportedException">A face or its geometry has no supported spline-sheet representation.</exception>
    public BrepRecord ReadSplineShell(ulong id)
    {
        var shell = RequireEntity(id, "OPEN_SHELL");
        var members = ReadList(id, shell.Parameters.ElementAtOrDefault(1), "shell faces");
        if (members.IsEmpty)
            throw new StepGeometryException(id, "The open shell has no faces.");
        return AssembleSplineSheet(id, members.Select(item => Reference(id, item, "shell face")));
    }

    private BrepRecord AssembleSplineSheet(ulong id, IEnumerable<ulong> faceIds)
    {
        var topology = new StepFaceTopology(this);
        var definitions = new List<StepFaceDefinition>();
        var loops = new List<LoopRecord>();
        var added = new HashSet<ulong>();
        foreach (var faceId in faceIds)
        {
            if (!added.Add(faceId))
                throw new StepGeometryException(faceId, "The open shell repeats a face instance.");
            definitions.Add(ReadFaceDefinition(faceId, topology, shellFlip: false, allowImplicit: false));
        }
        StepFaceDefinition[][] shells = [[.. definitions]];
        topology.ApplyVertexJoins(definitions.Select(face => face.Bounds));
        DropHairpinFaces(shells, topology);
        MergeTwinEdges(topology, shells[0].Select(face => face.Bounds));
        var faces = PrepareRetainedFaces(shells[0], topology, id);
        for (var i = 0; i < faces.Length; i++)
        {
            var face = faces[i];
            if (face.Surface is not BSplineSurface)
                throw new NotSupportedException($"STEP face #{face.Id} requires a tensor-product B-spline support.");
            faces[i] = CompletePolarSlit(face, topology, GetFaceTolerance(face.Id));
        }
        DropInnerSlits(topology, faces.Select(face => face.Bounds));
        for (var i = 0; i < faces.Length; i++)
        {
            var face = StartSplineClearOfFace(faces[i], topology, GetFaceTolerance(faces[i].Id));
            faces[i] = face with { Seam = face.Seam ?? PrepareSeam(face.Id, face.SupportId, face.Surface, face.Bounds, topology) };
        }
        PartitionSeamRims(topology, faces);
        var records = new List<FaceRecord>(faces.Length);
        var shell = AppendShell(id, declaredClosed: false, faces, topology, records, loops, trace: null, out var closed);
        return topology.Build(id, [.. loops], [.. records], [shell], CreateModelRegions([closed]));
    }

    private FaceRecord AppendSplineFace(ulong faceId, ulong supportId, BSplineSurface spline,
        StepFaceBounds bounds, bool reversed, StepFaceTopology topology, List<LoopRecord> loops, Bounds2d? faceDomain = null)
    {
        var boundaries = bounds.Edges;
        if (boundaries.Count == 0)
            throw new StepGeometryException(faceId, "A spline face requires an edge boundary.");
        if (!bounds.HasOuterEdge && boundaries.Count > 1)
            throw new StepGeometryException(faceId, "A spline face with several bounds requires an explicit outer bound.");
        var tolerance = GetFaceTolerance(faceId);
        var original = spline;
        var tookGiven = false;
        var continued = false;
        var singleBoundary = faceDomain is null && supportId != 0 && boundaries.Count == 1 && bounds.Vertices.Count == 0;
        FaceDomainRecord? seatedDomain = null;
        var staged = new List<(LoopRecord Closed, LoopRecord? Fitted)>(boundaries.Count);
        try
        {
            RecoverBoundaries(allowAuthoredExtension: true);
        }
        catch (StepGeometryException firstFailure) when (faceDomain is null && supportId != 0)
        {
            // assembly.rs::finish retries the entire face on the polynomial continuation
            // of the original patch, including the case without any authored pcurve.
            if (TryContinueSplineForSpatialEdges(original, boundaries, topology, tolerance) is not { } extended)
                throw;
            staged.Clear();
            seatedDomain = null;
            spline = extended;
            continued = true;
            try
            {
                RecoverBoundaries(allowAuthoredExtension: false);
            }
            catch (Exception retryFailure) when (IsImportFailure(retryFailure))
            {
                System.Runtime.ExceptionServices.ExceptionDispatchInfo.Throw(firstFailure);
                throw;
            }
        }

        var loopIndices = ImmutableArray.CreateBuilder<int>(boundaries.Count + bounds.Vertices.Count);
        foreach (var (closed, fitted) in staged)
        {
            if (fitted is not null)
                topology.CoverSplineLoopGaps(faceId, spline, fitted, tolerance, tookGiven);
            loopIndices.Add(loops.Count);
            loops.Add(closed);
        }
        AppendVertexLoops(spline, bounds.Vertices, tolerance, topology, loops, loopIndices);
        if (continued)
            topology.ContinuedPatchCount++;
        return new(SurfaceConverter.WriteSpline(spline), loopIndices.MoveToImmutable(), reversed, null)
        {
            ModeledDomain = seatedDomain,
        };

        void RecoverBoundaries(bool allowAuthoredExtension)
        {
            ParameterLoopUse[][] loopUses;
            try
            {
                loopUses = ReadUses(spline, repairDistantTrim: false);
            }
            catch (StepGeometryException) when (faceDomain is null && supportId != 0)
            {
                if (allowAuthoredExtension && TryContinueSplineForAuthoredTrims(spline, supportId, boundaries, tolerance) is { } longer)
                {
                    spline = longer;
                    continued = true;
                }
                loopUses = ReadUses(spline, repairDistantTrim: true);
            }

            // A rejected loop must not leak earlier loops or grow their shared
            // edge tolerances before the retry has selected its support.
            foreach (var uses in loopUses)
            {
                var fitted = BrepConverter.TryRecoverStepSplineLoop(spline, topology.Edges, uses, out var loop, tolerance, faceDomain,
                        MaximumSplineEdgeAllowance(tolerance) / 2) ||
                    (faceDomain is null && BrepConverter.TryRecoverTrackedSplineParameterLoop(spline, topology.Edges, uses, out loop, tolerance));
                if (!fitted && !(singleBoundary && bounds.HasOuterEdge && RequireEntity(supportId).Name == "B_SPLINE_SURFACE_WITH_KNOTS" &&
                        topology.TryRecoverWholeBilinearBoundary(spline, boundaries[0], uses, tolerance, out loop)) &&
                    !(singleBoundary && TryRecoverFittedSeam(uses, out loop)))
                    throw new StepGeometryException(faceId, "A spline face bound has no usable parameter loop.");
                var closedLoop = JoinPoleTrims(spline, loop!, topology.Edges);
                if (singleBoundary && bounds.HasOuterEdge && RequireEntity(supportId).Name == "B_SPLINE_SURFACE_WITH_KNOTS")
                    RequireSplineVertexClosure(faceId, spline, closedLoop, topology, tolerance);
                staged.Add((closedLoop, fitted ? loop : null));
            }
        }

        bool TryRecoverFittedSeam(ParameterLoopUse[] uses, [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out LoopRecord? loop)
        {
            if (!BrepConverter.TryRecoverStepFittedSeamLoop(spline, topology.Edges, uses, tolerance, out loop, out var gaps,
                    out var nativeSupport, out var seatSeam, out var completeNativeLoop))
                return false;
            var fittedSupport = nativeSupport ?? spline;
            if (topology.TryCoverFittedSeamGaps(fittedSupport, loop, uses, gaps, tolerance, nativeSupport is not null, seatSeam,
                    completeNativeLoop, out var fittedLoop, out seatedDomain))
            {
                spline = fittedSupport;
                loop = fittedLoop;
                return true;
            }

            return nativeSupport is not null &&
                BrepConverter.TryRecoverStepFittedSeamLoop(spline, topology.Edges, uses, tolerance, out loop, out gaps,
                    out _, out _, out _, tryNativeSeam: false) &&
                topology.TryCoverFittedSeamGaps(spline, loop, uses, gaps, tolerance, nativeSeam: false, seatSeam: false,
                    completeNativeLoop: false, out loop, out seatedDomain);
        }

        ParameterLoopUse[][] ReadUses(BSplineSurface form, bool repairDistantTrim)
        {
            var support = new PeriodicSplineSurface3d(form);
            // Assembly::add_face_with_pcurves passes one producer flag for all loops.
            // Rebuild it on a retry, before generated guides replace distant seeds.
            tookGiven = false;
            var all = new ParameterLoopUse[boundaries.Count][];
            for (var i = 0; i < all.Length; i++)
            {
                all[i] = ReadSplineLoopUses(faceId, boundaries[i], topology, supportId, support, tolerance, out var supplied,
                    repairDistantTrim);
                tookGiven |= supplied;
            }
            return all;
        }
    }

    // solidcore-step/src/assembly.rs::raise_edges. Bound the distance in the edge's own
    // clock. If the proof fails or exceeds the growth cap, the caller samples the lift.
    private static double MaximumSplineEdgeAllowance(double tolerance) => Math.Min(MaximumImportTolerance, 1000 * tolerance);

    internal static bool TryProveSplineEdgeTolerance(SurfaceBoundaryEdge edge, ICurve3d guide, BSplineSurface spline,
        double tolerance, double current, out double reach, out double guideReach,
         double? previousGuideAllowance = null, bool continueEndSpans = true)
    {
        const double provedGapFactor = 2;
        var held = Math.Min(current, previousGuideAllowance ?? Math.Min(tolerance, DefaultImportTolerance));
        var most = MaximumSplineEdgeAllowance(tolerance);
        reach = guideReach = 0;

        // An authored guide may just leave the natural rectangle. The kernel evaluates
        // the continued end polynomial there. Clipping the guide would change the gap.
        if (continueEndSpans && guide is BSplineCurve2d polynomial)
        {
            var box = spline.ActiveSurfaceBounds;
            foreach (var point in polynomial.ControlPoints)
                box = box.Include(point);
            try
            {
                spline = spline.ContinueEndpointSpanTo(box.U.Min, SurfaceParameterAxis.U)
                    .ContinueEndpointSpanTo(box.U.Max, SurfaceParameterAxis.U)
                    .ContinueEndpointSpanTo(box.V.Min, SurfaceParameterAxis.V)
                    .ContinueEndpointSpanTo(box.V.Max, SurfaceParameterAxis.V);
            }
            catch (ArithmeticException)
            {
                return false;
            }
        }

        if (!edge.Curve.TryBoundStepLiftGap(guide, spline, out var bound, edge.Interval, .01 * held, .5 * held, most / provedGapFactor) ||
            !(provedGapFactor * bound <= most))
            return false;
        guideReach = provedGapFactor * bound;
        if (guideReach > current)
            reach = guideReach;
        return true;
    }

    private sealed partial class StepFaceTopology
    {
        internal bool TryCoverFittedSeamGaps(BSplineSurface spline, LoopRecord unseated, ParameterLoopUse[] uses,
            double[] gaps, double tolerance, bool nativeSeam, bool seatSeam, bool completeNativeLoop,
            out LoopRecord loop, out FaceDomainRecord? seatedDomain)
        {
            loop = unseated;
            seatedDomain = null;
            var periodic = nativeSeam ? new PeriodicSplineSurface3d(spline) : null;
            if ((seatSeam || completeNativeLoop) && periodic is not null)
            {
                // Only the existing station admission is needed to decide whether the
                // two winding copies can be placed. Discard these temporary allowances.
                var seatingBounds = new Dictionary<int, double>();
                for (var i = 0; i < gaps.Length; i++)
                {
                    var index = uses[i].Edge;
                    var before = seatingBounds.GetValueOrDefault(index, Math.Max(tolerance, Edges[index].Tolerance));
                    var sample = MeasureFittedSplineEdgeTolerance(spline, unseated.Trims[i], index, tolerance, before, periodic,
                        seating: true);
                    seatingBounds[index] = Math.Max(before, sample.Tolerance);
                }

                loop = BrepConverter.SeatStepSplineUSeams(periodic, unseated,
                    edge => seatingBounds.GetValueOrDefault(edge, Math.Max(tolerance, Edges[edge].Tolerance)),
                    out seatedDomain);
                if (seatSeam && seatedDomain is null)
                    return false;
                if (completeNativeLoop)
                {
                    if (!BrepConverter.TryCompleteNativeStepSplineLoop(periodic, loop, out loop, out var completedDomain))
                        return false;
                    seatedDomain = completedDomain ?? seatedDomain ?? BrepConverter.ReadStepSplinePcurveDomain(periodic, loop);
                }
            }

            // assembly.rs::add_face_with_pcurves seats the seam before raise_edges.
            // Prove precisely the two traces the finished loop will publish.
            var reaches = new StepTrimAllowance[gaps.Length];
            var stagedTolerances = new Dictionary<int, double>();
            var stagedGuides = new Dictionary<int, double>();
            for (var i = 0; i < gaps.Length; i++)
            {
                var index = uses[i].Edge;
                var edge = Edges[index];
                if (!nativeSeam)
                {
                    var reach = double.BitIncrement(3 * gaps[i]);
                    if (!(reach > tolerance))
                        continue;
                    if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                        !(reach <= CoordinateConversion.Read(Vertex(start).Point)
                            .OffsetFrom(CoordinateConversion.Read(Vertex(end).Point)).Length / 8))
                        return false;

                    if (uses.Count(use => use.Edge == index) != 1)
                    {
                        reaches[i] = StepTrimAllowance.FromLift(gaps[i], reach, tolerance, edge.Tolerance, producer: false);
                        continue;
                    }
                }

                var current = stagedTolerances.GetValueOrDefault(index, edge.Tolerance);
                var guideReach = stagedGuides.GetValueOrDefault(index, GuideAllowance(index, tolerance));
                reaches[i] = MeasureFittedSplineEdgeTolerance(spline, loop.Trims[i], index, tolerance, current, periodic,
                    priorGuide: guideReach);
                if (reaches[i].Tolerance > guideReach)
                    stagedGuides[index] = reaches[i].Tolerance;
                if (!(reaches[i].Tolerance <= MaximumImportTolerance))
                    return false;
                // RaiseEdges reads the previous use's allowance. Apply the staged values after the loop has passed.
                if (reaches[i].Tolerance > current)
                    stagedTolerances[index] = reaches[i].Tolerance;
            }

            for (var i = 0; i < reaches.Length; i++)
                CoverSplineGap(uses[i].Edge, reaches[i]);
            return true;
        }

        internal void CoverSplineLoopGaps(ulong faceId, BSplineSurface spline, LoopRecord loop, double tolerance, bool producer)
        {
            var chart = new PeriodicSplineSurface3d(spline);
            var wrapped = chart.IsPeriodicU || chart.IsPeriodicV ? chart : null;
            foreach (var trim in loop.Trims)
            {
                if (trim.Edge is not { } index)
                    continue;

                var reach = MeasureFittedSplineEdgeTolerance(spline, trim, index, tolerance, periodic: wrapped, producer: producer);
                if (!(reach.Tolerance <= MaximumImportTolerance))
                    throw new StepGeometryException(faceId, "An edge lies off the spline face beyond the allowed edge tolerance.");
                CoverSplineGap(index, reach);
            }
        }

        // solidcore-step/src/assembly.rs::raise_edges. Distinguish the allowance needed
        // to keep topology valid from evidence that the export itself missed a surface.
        private readonly record struct StepTrimAllowance(double Tolerance, bool Report)
        {
            internal static StepTrimAllowance FromLift(double gap, double allowance, double tolerance, double current, bool producer)
            {
                // cover_edge records a guide's allowance before testing the spatial
                // threshold. A previous face can have raised only the latter.
                var fitSlack = !producer && gap <= 2 * Math.Min(tolerance, .001);
                return new(allowance, allowance > current && !fitSlack && 1.5 * gap > current);
            }
        }

        // The two occurrences of a seam share a spatial edge. A vertex or
        // spatial allowance already on that edge cannot loosen a new guide's proof.
        private readonly Dictionary<int, double> _guideAllowances = [];

        private double GuideAllowance(int index, double tolerance) =>
            Math.Max(Math.Min(tolerance, DefaultImportTolerance), _guideAllowances.GetValueOrDefault(index));

        // A certified lift covers every parameter,
        // including short spans between the 17 fallback stations in the edge's original clock.
        private StepTrimAllowance MeasureFittedSplineEdgeTolerance(BSplineSurface spline, TrimRecord use, int index, double tolerance,
            double? stagedTolerance = null, PeriodicSplineSurface3d? periodic = null, bool producer = false, double? priorGuide = null,
            bool seating = false)
        {
            const int samples = 16;
            const double surfaceGapMargin = 3;
            const double edgeGapMargin = 1.5;
            var edge = Modeled[index];
            var trace = UvCurveConverter.ToKernel((UvCurveRecord)use.ParameterCurve!);
            var current = Math.Max(tolerance, stagedTolerance ?? Edges[index].Tolerance);
            // assembly.rs::raise_edges runs on both copies of a seam. Certify the
            // original trim over the edge interval even on a reverse occurrence.
            // A periodic guide outside this support requires the wrapped fallback.
            if (!seating && trace is ICurve3d guide && TryProveSplineEdgeTolerance(edge, guide, spline, tolerance, current,
                    out _, out var guideReach, priorGuide ?? GuideAllowance(index, tolerance), continueEndSpans: periodic is null))
                return StepTrimAllowance.FromLift(guideReach * .5, guideReach, tolerance, current, producer);

            var domain = spline.ActiveSurfaceBounds;
            var gap = 0d;
            for (var k = 0; k <= samples; k++)
            {
                var parameter = k == samples ? edge.Interval.Max : edge.Interval.Min + edge.Interval.Length * (k / (double)samples);
                var uv = trace.Evaluate(parameter);
                if (periodic is not null)
                {
                    uv = periodic.WrapParameters(uv.X, uv.Y);
                    if (!domain.Contains(uv))
                        continue;
                }
                var point = edge.Curve.Evaluate(parameter);
                gap = Math.Max(gap, point.OffsetFrom(spline.Evaluate(uv.X, uv.Y)).Length);
            }

            var allowance = surfaceGapMargin * gap;
            var required = gap <= .5 * current || allowance > MaximumImportTolerance ? edgeGapMargin * gap : allowance;
            return StepTrimAllowance.FromLift(gap, required, tolerance, current, producer);
        }

        private void CoverSplineGap(int index, StepTrimAllowance raise)
        {
            var reach = raise.Tolerance;
            if (reach > 0)
                _guideAllowances[index] = Math.Max(_guideAllowances.GetValueOrDefault(index), reach);
            var edge = Edges[index];
            if (!(reach > Math.Max(edge.Tolerance, reader.DistanceToleranceMillimeters)))
                return;
            // An earlier measured gap on a shared edge remains reportable even
            // if a later, generated trim has a wider fitting allowance.
            if (raise.Report)
                _offSurfaceEdges.Add(index);
            Edges[index] = edge with { Tolerance = reach };
            RaiseEndpointReach(edge.StartVertex!.Value, reach);
            RaiseEndpointReach(edge.EndVertex!.Value, reach);
        }
    }

    private BSplineSurface RepairSplineControlNet(ulong faceId, BSplineSurface spline,
        StepFaceBounds bounds, StepFaceTopology topology)
    {
        var corners = bounds.Edges.SelectMany(loop => loop)
            .Select(use => CoordinateConversion.Read(topology.Vertex(topology.StartVertex(use)).Point))
            .Concat(bounds.Vertices.Select(vertex => vertex.Point))
            .Distinct()
            .ToArray();
        var tolerance = GetFaceTolerance(faceId);
        return SplineControlRepair.Unfold(spline.RepairBoundaryPoles(tolerance, corners), tolerance);
    }

    private double GetFaceTolerance(ulong id)
    {
        var tolerance = DistanceToleranceMillimeters;
        return tolerance <= SurfaceParameterCurves.MaximumTolerance ? tolerance :
            throw new StepGeometryException(id, "The distance uncertainty exceeds the supported fitting tolerance.");
    }

    private ParameterLoopUse[] ReadSplineLoopUses(ulong faceId, FaceBoundaryUse[] boundary, StepFaceTopology topology,
        ulong surfaceId, PeriodicSplineSurface3d support, double tolerance, out bool supplied, bool repairDistantTrim = true)
    {
        if (boundary.Length > SurfaceParameterCurves.MaximumBoundaryUses)
            throw new ArgumentOutOfRangeException(nameof(boundary));

        supplied = false;
        var uses = new ParameterLoopUse[boundary.Length];
        var alternatives = new UvCurveRecord?[boundary.Length];
        var periodic = support.IsPeriodicU || support.IsPeriodicV;
        var allowSeed = repairDistantTrim && boundary.Length >= 2;
        var seedLimit = allowSeed && periodic ? BrepConverter.GetDistantPeriodicSplineTrimLimit(boundary.Length) : 1;
        Span<int> seedIndices = stackalloc int[seedLimit];
        var seedCount = 0;
        ulong? firstSeedEdge = null;
        for (var i = 0; i < uses.Length; i++)
        {
            var use = boundary[i];
            var edge = use.Edge;
            var (first, second, isSeed) = use.SourceEdge is { } id
                ? ReadSplineFaceTrims(id, topology.Modeled[edge], surfaceId, support, periodic, tolerance, use.UnsplitInterval, allowSeed)
                : default;
            if (isSeed)
            {
                if (seedCount == seedIndices.Length && firstSeedEdge is { } previous)
                    throw InvalidAuthoredSplineTrim(previous, surfaceId);
                seedIndices[seedCount++] = i;
                firstSeedEdge ??= use.SourceEdge;
            }
            if (first is not null && !isSeed && topology.Edges[edge].CurveLabel is null)
                supplied = true;
            uses[i] = new(edge, use.IsReversed, first);
            alternatives[i] = second;
        }
        if (alternatives.Any(static alternative => alternative is not null))
            SelectSplineLoopBranches(faceId, topology, support, uses, alternatives, tolerance);
        if (firstSeedEdge is not { } edgeId)
            return uses;

        return BrepConverter.TryReplaceDistantSplineParameterTrims(support, topology.Edges, uses, seedIndices[..seedCount],
            tolerance, out var repaired)
            ? repaired
            : throw InvalidAuthoredSplineTrim(edgeId, surfaceId);
    }

    private (UvCurveRecord? First, UvCurveRecord? Second, bool IsSeed) ReadSplineFaceTrims(ulong edgeId,
        SurfaceBoundaryEdge edge, ulong surfaceId, PeriodicSplineSurface3d support, bool periodic, double tolerance,
        ParameterInterval? unsplit, bool allowSeed)
    {
        if (surfaceId == 0)
            return default; // The constructed chart requires trims recovered from spatial edges.
        var hadAuthoredTrim = false;
        UvCurveRecord? first = null;
        UvCurveRecord? distant = null;
        foreach (var candidate in ReadAuthoredSplineTrims(edgeId, surfaceId))
        {
            hadAuthoredTrim = true;
            var authored = ReadParameterCurve(candidate);
            if (!(authored.DomainStart < authored.DomainEnd) ||
                !double.IsFinite(authored.DomainEnd - authored.DomainStart))
                throw new NotSupportedException($"STEP face trim #{candidate} requires a bounded parameter curve.");

            var spline = authored.GetSpline(new(authored.DomainStart, authored.DomainEnd));
            var forward = Normalize(spline);
            var aligned = TryAlign(forward);
            if (aligned is null)
            {
                var backward = Normalize(spline.Reverse());
                aligned = TryAlign(backward);
                if (aligned is null)
                {
                    if (allowSeed && first is null)
                        distant ??= SelectDistantSeed(forward, backward);
                    continue;
                }
            }
            if (!periodic)
                return (aligned, null, false);
            if (first is not null)
                return (first, aligned, false);
            first = aligned;
        }
        if (hadAuthoredTrim && first is null)
            return distant is not null ? (distant, null, true) : throw InvalidAuthoredSplineTrim(edgeId, surfaceId);
        return (first, null, false);

        UvCurveRecord Normalize(BSplineCurve oriented)
        {
            var normalized = oriented.Reparameterize(unsplit ?? edge.Interval);
            return StepParameterCurve.WriteSpline(unsplit is null ? normalized : normalized.Extract(edge.Interval));
        }

        UvCurveRecord? SelectDistantSeed(UvCurveRecord forward, UvCurveRecord backward)
        {
            var forwardSeed = ReadSeed(forward);
            var backwardSeed = ReadSeed(backward);
            var firstSeed = forwardSeed ?? backwardSeed;
            if (firstSeed is null ||
                !SurfaceParameterCurves.TryOrientDistantSplineTrim(support, edge, firstSeed, backwardSeed ?? firstSeed,
                    tolerance, out var reverseSeed))
                return null;
            return forwardSeed is null || reverseSeed ? backward : forward;
        }

        ICurve2d? ReadSeed(UvCurveRecord record)
        {
            var uv = UvCurveConverter.ReadCurve(record);
            // Open charts can retrack the authored lift only if the original UV controls fit the chart.
            return periodic || support.TryConstrainParameterCurve(uv, 0, out var confined, out _) && ReferenceEquals(uv, confined)
                ? uv
                : null;
        }

        UvCurveRecord? TryAlign(UvCurveRecord record)
        {
            var uv = UvCurveConverter.ReadCurve(record);
            // A periodic chart evaluates translated copies of its trim. Knot clamping would
            // move the branch rather than repair its lift.
            if (periodic)
                return TrimMatchesEdge(uv, support, edge, tolerance) ? record : null;
            return support.TryConstrainParameterCurve(uv, tolerance, out var constrained, out _) &&
                TrimMatchesEdge(constrained, support, edge, tolerance)
                ? UvCurveConverter.ToRecord(constrained)
                : null;
        }
    }

    private static StepGeometryException InvalidAuthoredSplineTrim(ulong edgeId, ulong surfaceId) =>
        new(edgeId, $"The authored trim on support #{surfaceId} cannot be aligned and constrained within the distance uncertainty.");

    private IEnumerable<ulong> ReadAuthoredSplineTrims(ulong edgeId, ulong surfaceId)
    {
        var entity = RequireEntity(edgeId);
        var geometry = RequireEntity(ReferenceAt(entity, 3, "edge geometry"));
        while (geometry.Name == "TRIMMED_CURVE")
            geometry = RequireEntity(ReferenceAt(geometry, 1, "edge basis curve"));
        if (geometry.Name is not ("SURFACE_CURVE" or "SEAM_CURVE" or "INTERSECTION_CURVE" or "BOUNDED_SURFACE_CURVE"))
            yield break;

        var items = ReadList(geometry.Id, geometry.Parameters.ElementAtOrDefault(2), "associated geometry");
        if (items.Length > 2)
            throw new StepGeometryException(geometry.Id, "A surface curve can have at most two associated geometry items.");
        foreach (var item in items)
        {
            var candidate = RequireEntity(Reference(geometry.Id, item, "associated geometry"));
            if (candidate.Name == "PCURVE" && ReferenceAt(candidate, 1, "parameter curve surface") == surfaceId)
                yield return candidate.Id;
        }
    }

    private static bool TrimMatchesEdge(ICurve2d trim, ISurface3d support, SurfaceBoundaryEdge edge, double tolerance)
    {
        const int segments = 16;
        for (var i = 0; i <= segments; i++)
        {
            var t = i == segments ? edge.Interval.Max : edge.Interval.Min + edge.Interval.Length * (i / (double)segments);
            var side = i == segments ? SplineKnotSide.Left : SplineKnotSide.Right;
            if (!Matches(t, side))
                return false;
        }

        var uvKnots = trim switch
        {
            BSplineCurve2d polynomial => polynomial.Knots,
            HomogeneousBSplineCurve2d rational => rational.Knots,
            _ => ReadOnlySpan<double>.Empty,
        };
        var edgeKnots = edge.Curve switch
        {
            BSplineCurve polynomial => polynomial.Knots,
            HomogeneousBSplineCurve rational => rational.Knots,
            _ => ReadOnlySpan<double>.Empty,
        };
        return MatchesSpans(uvKnots) && MatchesSpans(edgeKnots);

        bool MatchesSpans(ReadOnlySpan<double> knots)
        {
            for (var i = 1; i < knots.Length; i++)
            {
                var start = Math.Max(edge.Interval.Min, knots[i - 1]);
                var end = Math.Min(edge.Interval.Max, knots[i]);
                if (start < end && (!Matches(start, SplineKnotSide.Right) ||
                    !Matches(start + (end - start) / 2, SplineKnotSide.Right) || !Matches(end, SplineKnotSide.Left)))
                    return false;
            }
            return true;
        }

        bool Matches(double t, SplineKnotSide side)
        {
            var uv = trim.Evaluate(t, side);
            Point3d lifted;
            try
            {
                lifted = support.Evaluate(uv.X, uv.Y);
            }
            catch (ArgumentOutOfRangeException)
            {
                return false;
            }
            return lifted.OffsetFrom(edge.Curve.Evaluate(t, side)).Length <= tolerance;
        }
    }
}
