// Adapts item_shells and shell_faces in SolidCore's solidcore-step/src/topology.rs.
// Closed edge incidence follows solidcore-step/src/assembly.rs::orient_shell. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const int MaxShells = 1024;

    /// <summary>Reads an open or closed STEP shell with shared edge and vertex tables.</summary>
    /// <param name="id">An OPEN_SHELL, CLOSED_SHELL or oriented shell instance ID.</param>
    /// <returns>The B-rep sheet or the solid bounded by that shell.</returns>
    /// <remarks>Planar, tensor-product spline and supported analytic faces can appear in the same shell.</remarks>
    /// <exception cref="StepGeometryException">A reference, face boundary or shell incidence is invalid.</exception>
    /// <exception cref="NotSupportedException">The shell or a face uses an unsupported STEP entity.</exception>
    public BrepRecord ReadShell(ulong id)
    {
        var shell = ReadShellDefinition(id);
        return AssembleShells(id, [shell], solid: false);
    }

    /// <summary>Reads the bodies of a STEP shell-based surface model.</summary>
    /// <param name="id">A SHELL_BASED_SURFACE_MODEL instance ID.</param>
    /// <returns>One body for shells of the same kind, or one body per shell when open and closed shells are mixed.</returns>
    /// <remarks>For a mixed model, the closed shells are returned first, preserving file order within each kind.</remarks>
    /// <exception cref="StepGeometryException">A reference, shell boundary or face is invalid.</exception>
    /// <exception cref="NotSupportedException">The model includes an unsupported STEP entity.</exception>
    public ImmutableArray<BrepRecord> ReadSurfaceModel(ulong id)
    {
        var shells = ReadSurfaceModelDefinitions(id);
        if (shells.All(shell => shell.IsClosed == shells[0].IsClosed))
            return [AssembleShells(id, shells, solid: false)];
        return [.. shells.OrderByDescending(shell => shell.IsClosed)
            .Select(shell => AssembleShells(shell.Id, [shell], solid: false))];
    }

    private StepShellDefinition[] ReadSurfaceModelDefinitions(ulong id)
    {
        var model = RequireEntity(id, "SHELL_BASED_SURFACE_MODEL");
        var members = ReadList(id, model.Parameters.ElementAtOrDefault(1), "surface model shells");
        if (members.Length is < 1 or > MaxShells)
            throw new StepGeometryException(id, "The surface model has an unsupported number of shells.");
        var shells = members.Select(member => ReadShellDefinition(Reference(id, member, "surface model shell"))).ToArray();
        if (shells.Select(shell => shell.Id).Distinct().Count() != shells.Length)
            throw new StepGeometryException(id, "The surface model repeats a shell instance.");
        return shells;
    }

    /// <summary>Reads a STEP manifold solid and any authored cavity shells.</summary>
    /// <param name="id">A MANIFOLD_SOLID_BREP, BREP_WITH_VOIDS or FACETED_BREP instance ID.</param>
    /// <returns>The exterior, one material region and one void region per cavity shell, or open facets for exterior doubled voids.</returns>
    /// <remarks>Closed shell directions are made consistent along shared edges. Measurable shell volumes determine
    /// the outward side of the outer shell and the inward side of each cavity. The assembly may collapse a refused
    /// narrow face when it can certify the preserved boundary and shell directions at the reader's tolerance.</remarks>
    /// <exception cref="StepGeometryException">The shell or one of its references is invalid or open.</exception>
    /// <exception cref="NotSupportedException">A face or boundary has no supported representation.</exception>
    public BrepRecord ReadSolid(ulong id) => ReadSolid(id, out _);

    internal BrepRecord ReadSolid(ulong id, out int certifiedShellSigns)
    {
        var shells = ReadSolidDefinitions(id);
        var trace = new StepImportTrace(MaximumFacesPerImport);
        var record = ReadWithSliverRepair((reader, attempt) => reader.ReadAssembledSolid(id, shells, attempt), ref trace);
        certifiedShellSigns = trace.CertifiedShellSigns;
        return record;
    }

    private BrepRecord ReadAssembledSolid(ulong id, IReadOnlyList<StepShellDefinition> shells, StepImportTrace trace)
    {
        var record = AssembleShells(id, shells, solid: true, trace);
        return trace.WasReadAsSheets ? record : OrientSolidShells(id, record, trace);
    }

    private List<StepShellDefinition> ReadSolidDefinitions(ulong id, bool requireClosed = true)
    {
        var solid = RequireEntity(id);
        if (solid.Records.Length != 1 || solid.Name is not ("MANIFOLD_SOLID_BREP" or "BREP_WITH_VOIDS" or "FACETED_BREP"))
            throw new NotSupportedException($"STEP instance #{id} is not a supported manifold solid.");
        var shell = ReadShellDefinition(ReferenceAt(solid, 1, "solid outer shell"));
        if (requireClosed && !shell.IsClosed)
            throw new StepGeometryException(id, "A manifold solid requires a closed outer shell.");
        var shells = new List<StepShellDefinition> { shell };
        if (solid.Name == "BREP_WITH_VOIDS")
        {
            var voids = ReadList(id, solid.Parameters.ElementAtOrDefault(2), "cavity shells");
            if (voids.Length is < 1 or >= MaxShells)
                throw new StepGeometryException(id, $"A solid with voids must have between one and {MaxShells - 1} cavity shells.");
            foreach (var item in voids)
            {
                var cavity = ReadShellDefinition(Reference(id, item, "cavity shell"));
                if (requireClosed && !cavity.IsClosed)
                    throw new StepGeometryException(id, "A cavity requires a closed shell.");
                shells.Add(cavity);
            }
        }
        return shells;
    }

    private StepShellDefinition ReadShellDefinition(ulong id)
    {
        var shell = ReadData(() => _geometryRecords.ReadTopologyShell(id));
        var basisId = shell.BasisId ?? id;
        if (shell.FaceIds.IsEmpty)
            throw new StepGeometryException(basisId, "The shell has no faces.");
        return new(basisId, shell.IsClosed, !shell.IsForward, shell.FaceIds);
    }

    private BrepRecord AssembleShells(ulong id, IReadOnlyList<StepShellDefinition> shells, bool solid,
        StepImportTrace? import = null, StepSheetRecovery? recovery = null)
    {
        var topology = new StepFaceTopology(this);
        var faces = new List<FaceRecord>();
        var loops = new List<LoopRecord>();
        var faceIds = new HashSet<ulong>();
        Dictionary<ulong, bool>? repairs = null;
        if (import is not null && !import.SliverRepairs.IsEmpty)
        {
            repairs = [];
            foreach (var request in import.SliverRepairs)
            {
                if (!repairs.TryAdd(request.EntityId, request.CanCollapseZeroAreaFace))
                    throw new StepGeometryException(request.EntityId, "The same sliver is named by more than one repair request.");
            }
        }
        var authored = shells.Select(shell => ReadShellFaces(shell, topology, faceIds, import, recovery)).ToArray();
        var readAsSheets = recovery is { ReadAsSheets: true };
        if (readAsSheets)
            for (var i = 0; i < authored.Length; i++)
                if (authored[i].Length == 0)
                    throw new StepGeometryException(shells[i].Id, "The shell has no faces after the requested omissions.");
        if (import is not null)
            import.WasReadAsSheets = readAsSheets;
        topology.ApplyVertexJoins(authored.SelectMany(shell => shell).Select(face => face.Bounds));
        if (solid && recovery is null && repairs is null && ReadExteriorVoidFacets(authored, topology) is { } facets)
            return AssembleExteriorVoidFacets(id, facets, topology, import);
        var foldedWalls = DropHairpinFaces(authored, topology);
        if (import is not null)
            import.FoldedWallCount = foldedWalls;
        if (repairs is not null && import is not null)
            foreach (var (sliver, canCollapseZeroAreaFace) in repairs)
            {
                if (!TryCollapseStepSliver(sliver, shells, authored, topology, canCollapseZeroAreaFace))
                    throw new StepGeometryException(sliver, "The face does not have certifiably coincident sliver boundaries.");
                import.RemovedSlivers.Add(sliver);
            }
        MergeTwinEdges(topology, authored.SelectMany(shell => shell).Select(face => face.Bounds));
        if (!readAsSheets)
            PairTangentSlitEdges(topology, authored, shells);
        var prepared = authored.Select((shell, i) => PrepareRetainedFaces(shell, topology, shells[i].Id)).ToArray();
        if (!readAsSheets)
            RebuildMissingStepWalls(id, prepared, topology, import);
        if (solid && !readAsSheets && repairs is null && prepared is [[var hornFace]] && shells[0].IsClosed &&
            TryAssembleWholeHornTorus(id, shells[0].Id, hornFace, topology) is { } horn)
        {
            import?.FaceOrigins.Add(hornFace.Id);
            return horn;
        }
        foreach (var shell in prepared)
            for (var i = 0; i < shell.Length; i++)
            {
                var face = shell[i];
                var reach = GetFaceTolerance(face.Id);
                shell[i] = face.Surface switch
                {
                    SphereSurface3d => CompleteSphericalSlit(face, topology, reach),
                    TorusSurface3d => CompleteTorusSlit(face, topology, reach),
                    BSplineSurface or PlacedRevolutionSurface3d => CompletePolarSlit(face, topology, reach),
                    _ => face,
                };
            }
        var bodyFaces = prepared.SelectMany(facesInShell => facesInShell);
        var closedSurfaceUsers = IndexClosedSurfaceEdgeUsers(bodyFaces);
        foreach (var shell in prepared)
        {
            for (var i = 0; i < shell.Length; i++)
            {
                var face = shell[i];
                if (face.Seam is StepTorusSlitSeam or StepPolarSlitSeam)
                    continue;
                var tolerance = GetFaceTolerance(face.Id);
                var outside = PrepareTorusOutside(face, topology, closedSurfaceUsers, tolerance);
                var surface = outside?.Surface ?? SeatTorusSeams(
                    CompleteSphericalOutside(face, topology, closedSurfaceUsers, tolerance), face.Bounds, topology, tolerance);
                shell[i] = face with { Surface = surface, Seam = outside };
            }
        }
        DropInnerSlits(topology, bodyFaces.Select(face => face.Bounds));
        var poles = new List<StepPoleCut>();
        foreach (var shell in prepared)
        {
            for (var i = 0; i < shell.Length; i++)
            {
                var tolerance = GetFaceTolerance(shell[i].Id);
                var face = StartSplineClearOfFace(shell[i], topology, tolerance);
                var polarLoops = ReadPoleCuts(face.Surface, face.Bounds, topology, tolerance, poles);
                var seam = face.Seam ?? PrepareSeam(face.Id, face.SupportId, face.Surface, face.Bounds, topology, polarLoops);
                var surface = seam is null && face.Surface is ToroidalSurface3d toroidal &&
                    Math.Abs(toroidal.MajorRadius) <= toroidal.MinorRadius
                    ? BoundToroidalPatch(face.Id, toroidal, face.Bounds, topology, tolerance)
                    : face.Surface;
                shell[i] = face with { Surface = surface, Seam = seam };
            }
        }
        PartitionSeamRims(topology, bodyFaces, poles);
        AlignAnalyticCharts(prepared, topology, GetFaceTolerance(id), solid && !readAsSheets);
        var shellRecords = ImmutableArray.CreateBuilder<ShellRecord>(shells.Count);
        var closed = new bool[shells.Count];
        for (var i = 0; i < shells.Count; i++)
        {
            var shell = shells[i];
            shellRecords.Add(AppendShell(shell.Id, shell.IsClosed && !readAsSheets, prepared[i], topology, faces, loops, import, out closed[i]));
            if (import is not null)
                foreach (var face in prepared[i])
                    import.FaceOrigins.Add(face.Id);
        }

        var regions = solid && !readAsSheets ? CreateSolidRegions(shells.Count) :
            CreateModelRegions(closed, recoverCavities: readAsSheets && solid);
        return topology.Build(id, [.. loops], [.. faces], shellRecords.MoveToImmutable(), regions, import);
    }

    internal static ImmutableArray<RegionRecord> CreateSolidRegions(int count)
    {
        var regions = ImmutableArray.CreateBuilder<RegionRecord>(count + 1);
        regions.Add(new(true, false, [new(0, false)]));
        // A portable shell uses the direction of its first occurrence in the region table.
        regions.Add(new(false, false, [.. Enumerable.Range(0, count).Select(index => new ShellUseRecord(index, index == 0))]));
        for (var i = 1; i < count; i++)
            regions.Add(new(false, true, [new(i, true)]));
        return regions.MoveToImmutable();
    }

    internal static ImmutableArray<RegionRecord> CreateModelRegions(bool[] closed, bool recoverCavities = false)
    {
        var regions = ImmutableArray.CreateBuilder<RegionRecord>();
        regions.Add(new(true, false, [.. Enumerable.Range(0, closed.Length).Select(index => new ShellUseRecord(index, false))]));
        for (var i = 0; i < closed.Length; i++)
            if (closed[i])
                regions.Add(new(false, recoverCavities && i > 0, [new(i, true)]));
        return regions.ToImmutable();
    }

    private StepFaceDefinition[] ReadShellFaces(StepShellDefinition shell, StepFaceTopology topology, HashSet<ulong> faceIds,
        StepImportTrace? import, StepSheetRecovery? recovery)
    {
        var definitions = new StepFaceDefinition[shell.FaceIds.Length];
        var count = 0;
        for (var i = 0; i < definitions.Length; i++)
        {
            var authoredId = shell.FaceIds[i];
            if (recovery?.Omit(authoredId) == true)
                continue;
            var (faceId, flip) = ResolveShellFace(authoredId, shell.IsReversed);
            if (faceId != authoredId && recovery?.Omit(faceId) == true)
                continue;
            import?.CountFace(faceId, faceIds.Count);
            if (!faceIds.Add(faceId))
                throw new StepGeometryException(faceId, "The body repeats a face instance.");
            definitions[count++] = ReadFaceDefinition(faceId, topology, flip, allowImplicit: true);
        }
        return count == definitions.Length ? definitions : definitions[..count];
    }

    private StepFaceDefinition ReadFaceDefinition(ulong faceId, StepFaceTopology topology, bool shellFlip, bool allowImplicit)
    {
        var face = ReadSupportedFace(faceId, allowImplicit);
        var implicitPlane = face.Name == "FACE";
        var reversed = !implicitPlane && !ReadBoolean(face, 3);
        var bounds = ReadFaceBounds(face, reversed, topology);
        var supportId = implicitPlane ? 0 : ReferenceAt(face, 2, "face support");
        return new(faceId, supportId, bounds, implicitPlane, reversed, shellFlip);
    }

    private PreparedStepFace[] PrepareRetainedFaces(StepFaceDefinition[] faces, StepFaceTopology topology, ulong shellId)
    {
        if (faces.Length == 0)
            throw new StepGeometryException(shellId, "The shell has no faces after removing folded walls.");
        var prepared = new PreparedStepFace[faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            var face = faces[i];
            var tolerance = GetFaceTolerance(face.Id);
            var (surface, flips) = face.ImplicitPlane ? (InferFacePlane(face.Id, face.Bounds, topology), false) :
                CanonicalFaceSupport(face.SupportId, ReadFaceSupport(face.SupportId, tolerance), face.Bounds, topology, tolerance);
            var supportId = face.SupportId;
            if (surface is LinearExtrusionSurface3d extrusion)
            {
                surface = BoundExtrudedFace(face.Id, extrusion, face.Bounds, topology, out var changesChart, out var extrusionFlips);
                if (changesChart)
                    supportId = 0;
                flips ^= extrusionFlips;
            }
            else if (surface is PlacedRevolutionSurface3d revolution)
            {
                surface = BoundRevolvedFace(face.Id, revolution, face.Bounds, topology, out var revolutionFlips);
                flips ^= revolutionFlips;
            }
            else if (surface is ToroidalSurface3d toroidal && Math.Abs(toroidal.MajorRadius) > toroidal.MinorRadius)
            {
                // For a negative major radius, the positive-radius chart uses (u + π, π - v).
                // The second coordinate reverses the authored normal as well as the loops.
                surface = new TorusSurface3d(toroidal.Frame, Math.Abs(toroidal.MajorRadius), toroidal.MinorRadius);
                flips ^= toroidal.MajorRadius < 0;
            }
            else if (surface is BSplineSurface spline)
                surface = RepairSplineControlNet(face.Id, spline, face.Bounds, topology);
            var bounds = flips ? ReverseFaceBounds(face.Bounds) : face.Bounds;
            prepared[i] = new(face.Id, supportId, surface, bounds, face.ImplicitPlane, face.Reversed ^ flips, face.ShellFlip, null);
        }
        return prepared;
    }

    private ShellRecord AppendShell(ulong id, bool declaredClosed, PreparedStepFace[] prepared, StepFaceTopology topology,
        List<FaceRecord> faces, List<LoopRecord> loops, StepImportTrace? trace, out bool closed)
    {
        var uses = new FaceUseRecord[prepared.Length];
        for (var i = 0; i < uses.Length; i++)
        {
            var face = prepared[i];
            FaceRecord record;
            try
            {
                record = RepairFaceLoops(AppendPreparedFace(face, topology, loops, trace), loops,
                    face.Bounds.HasOuterEdge || face.Seam is not null, topology, face.Id, trace);
            }
            catch (Exception error) when (trace is not null && IsImportFailure(error))
            {
                trace.FailedFace = face.Id;
                throw;
            }
            uses[i] = new(faces.Count, record.FirstSideIsReversed ^ face.ShellFlip);
            faces.Add(record);
        }
        closed = declaredClosed || IsClosedByIncidence(uses, faces, loops);
        if (closed)
        {
            var repaired = OrientClosedShell(id, uses, faces, loops);
            if (trace is not null)
                trace.RepairedShellParity |= repaired;
        }
        return new([.. uses], []);
    }

    private FaceRecord AppendPreparedFace(PreparedStepFace face, StepFaceTopology topology, List<LoopRecord> loops,
        StepImportTrace? trace)
    {
        var bounds = topology.ExpandEdgeUses(face.Bounds);
        if (face.Seam is StepPolarSlitSeam polar)
            return AppendPolarSlit(face, bounds, polar, topology, loops);
        if (face.Surface is BSplineSurface spline)
            return face.Seam switch
            {
                StepBandSeam splineBand => AppendSplineBand(face, spline, bounds, splineBand, topology, loops),
                StepSplineCapSeam cap => AppendSplineCap(face, spline, bounds, cap, topology, loops),
                _ => AppendSplineFace(face.Id, face.SupportId, spline, bounds, face.Reversed, topology, loops),
            };
        if (face.Seam is StepBandSeam band)
            return AppendBand(face.Id, face.Surface, bounds, band, face.Reversed, topology, loops);
        if (face.Seam is StepAnalyticCapSeam pole)
            return AppendAnalyticCap(face, bounds, pole, topology, loops);
        if (face.Seam is StepToroidalSeam toroidal)
            return AppendToroidalSeam(face, (ToroidalSurface3d)face.Surface, bounds, toroidal, topology, loops);
        if (face.Seam is StepTorusOutsideSeam torus)
            return AppendTorusOutside(face, torus, bounds, topology, loops);
        if (face.Seam is StepTorusSlitSeam)
            return AppendTorusSlit(face, bounds, topology, loops);
        return face.Surface is PlanarSurface3d plane
            ? AppendPlanarFace(face.Id, plane, bounds, face.Reversed, topology, loops, face.ImplicitPlane, trace)
            : AppendAnalyticFace(face.Id, face.Surface, bounds, face.Reversed, topology, loops, face.Chart);
    }

    private void PartitionSeamRims(StepFaceTopology topology, IEnumerable<PreparedStepFace> faces,
        IReadOnlyList<StepPoleCut>? poles = null)
    {
        var cuts = new List<StepBandHit>();
        foreach (var face in faces)
        {
            switch (face.Seam)
            {
                case StepBandSeam band:
                    cuts.Add(band.Lower);
                    cuts.Add(band.Upper);
                    break;
                case StepSplineCapSeam cap:
                    cuts.Add(cap.Rim);
                    break;
                case StepAnalyticCapSeam cap:
                    cuts.Add(cap.Rim);
                    break;
                case StepToroidalSeam toroidal:
                    cuts.Add(toroidal.First);
                    if (toroidal.Second is { } second)
                        cuts.Add(second);
                    break;
            }
            PlanWoundCuts(face, topology, cuts);
        }
        if (poles is not null)
            cuts.AddRange(poles.Select(pole => pole.Hit));
        topology.PartitionEdges(cuts);
        if (poles is not null)
            foreach (var pole in poles.DistinctBy(pole => topology.SeamVertex(pole.Hit)))
                topology.SnapPoleVertex(pole);
    }

    private static BrepRecord OrientSolidShells(ulong id, BrepRecord record, StepImportTrace trace)
    {
        // STEP must see the authored sides before general record import repairs a cavity.
        // STEP supplies the side facing out of the material for each shell.
        // The portable table stores the first region occurrence: the exterior
        // for the outer boundary, but the material itself for each void.
        if (record.Shells.Length > 1)
        {
            var occurrences = record.Shells.ToBuilder();
            for (var i = 1; i < occurrences.Count; i++)
                occurrences[i] = ReverseShellOccurrence(occurrences[i]);
            record = record with { Shells = occurrences.MoveToImmutable() };
        }
        var body = BrepConverter.ReadUnorientedKernel(record);
        if (!body.IsManifoldSolid)
            throw new StepGeometryException(id, "The solid's shells do not have manifold edge incidence.");

        var center = ShellFluxCenter(record);
        var materialSides = body.Regions[1].Shells;
        var shells = record.Shells.ToBuilder();
        var required = trace.RepairedShellParity || trace.RemovedSlivers.Count > 0;
        for (var i = 0; i < shells.Count; i++)
        {
            var cavity = i > 0;
            if (!required && EstimateSupportsShell(body, materialSides[i], center, cavity))
                continue;

            var (large, estimate) = ShellSignCells(record, i);
            const int cellLimit = 1 << 14;
            var overBudget = large && estimate > cellLimit;
            var sign = BrepVolumeSign.Undecided;
            if (!overBudget)
            {
                trace.CertifiedShellSigns++;
                var isolated = record.Shells.Length == 1 ? body :
                    BrepConverter.ReadUnorientedKernel(record.CopyShellAsMaterial(record.Regions[1].Shells[i]));
                // A consistently written solid without voids can keep its
                // authored sides. Bound that optional proof even for small nets.
                sign = large || !required && shells.Count == 1
                    ? isolated.GetCertifiedVolumeSignWithinCells(cellLimit, out overBudget)
                    : isolated.GetCertifiedVolumeSign();
            }
            if (sign == BrepVolumeSign.Undecided)
            {
                if (required)
                {
                    if (overBudget)
                        throw new StepGeometryException(id, FormattableString.Invariant(
                            $"The shell's volume sign is not certified within its work budget (a net past 4096 control points, some {estimate} enclosure cells)."));
                    throw new StepGeometryException(id, "The repaired shell's volume sign is not certified.");
                }
                // Retain the authored side. An undecided outer shell leaves
                // the remaining sides as written; each void is independent.
                if (!cavity)
                    break;
                continue;
            }
            if ((sign == BrepVolumeSign.Positive) == cavity)
            {
                shells[i] = ReverseShellOccurrence(shells[i]);
                if (!cavity && !required)
                    trace.TurnedSolid = true;
            }
        }
        return record with { Shells = shells.MoveToImmutable() };
    }

    private static ShellRecord ReverseShellOccurrence(ShellRecord shell) =>
        shell with { Faces = [.. shell.Faces.Select(use => use with { IsReversed = !use.IsReversed })] };

    // solidcore-step/src/kernel.rs::sign_cells_estimate. A short use can
    // refer to a long spline, so controls only veto the expensive large nets.
    private static (bool Large, long Estimate) ShellSignCells(BrepRecord record, int shell)
    {
        const int smallNet = 4096;
        var large = false;
        long estimate = 0;
        foreach (var side in record.Shells[shell].Faces)
        {
            var face = record.Faces[side.Face];
            if (face.Surface is { } surface)
                large |= Math.Max(surface.KnotsU.Length - surface.DegreeU - 1,
                    surface.KnotsV.Length - surface.DegreeV - 1) > smallNet;
            foreach (var loop in face.Loops)
                foreach (var use in record.Loops[loop].Trims)
                {
                    if (use.Edge is not { } edge)
                        continue;
                    var spatial = Controls(record.Edges[edge].Curve);
                    var count = Math.Max(Controls(use.ParameterCurve), spatial);
                    large |= count > smallNet;
                    estimate += count + spatial / 2L;
                }
        }
        return (large, estimate);

        static int Controls(CurveRecord curve) => curve switch
        {
            SplineCurveRecord spline => spline.Controls.Length,
            HomogeneousSplineCurveRecord raw => raw.Controls.Length,
            SplineCurve2dRecord spline => spline.Controls.Length,
            HomogeneousSplineCurve2dRecord raw => raw.Controls.Length,
            _ => 0,
        };
    }

    private (ulong FaceId, bool Reversed) ResolveShellFace(ulong id, bool reversed)
    {
        var occurrence = ReadData(() => _geometryRecords.ResolveTopologyFace(id, MaxGeometryDepth));
        return (occurrence.FaceId, reversed ^ !occurrence.IsForward);
    }

    private static bool IsClosedByIncidence(FaceUseRecord[] uses, IReadOnlyList<FaceRecord> faces, IReadOnlyList<LoopRecord> loops)
    {
        var edges = new Dictionary<int, int>();
        foreach (var use in uses)
        foreach (var loop in faces[use.Face].Loops)
        foreach (var trim in loops[loop].Trims)
            if (trim.Edge is int edge)
                edges[edge] = edges.GetValueOrDefault(edge) + 1;
        return edges.Count > 0 && edges.Values.All(count => count >= 2);
    }

    private static bool OrientClosedShell(ulong id, FaceUseRecord[] uses, IReadOnlyList<FaceRecord> faces,
        IReadOnlyList<LoopRecord> loops)
    {
        var adjacency = new List<(int Face, bool OppositeSide)>[uses.Length];
        var incidence = new Dictionary<int, (int Face, bool Reversed, bool Paired)>();
        for (var i = 0; i < uses.Length; i++)
        {
            foreach (var loop in faces[uses[i].Face].Loops)
            foreach (var trim in loops[loop].Trims)
            {
                if (trim.Edge is not int edge)
                    continue;
                if (!incidence.TryGetValue(edge, out var first))
                {
                    incidence.Add(edge, (i, trim.IsReversed, false));
                    continue;
                }
                if (first.Paired)
                    throw new StepGeometryException(id, "A manifold shell edge has more than two uses.");
                incidence[edge] = (first.Face, first.Reversed, true);
                var oppositeSide = first.Reversed == trim.IsReversed;
                (adjacency[i] ??= []).Add((first.Face, oppositeSide));
                (adjacency[first.Face] ??= []).Add((i, oppositeSide));
            }
        }
        if (incidence.Count == 0 || incidence.Values.Any(use => !use.Paired))
            throw new StepGeometryException(id, "A closed shell edge is missing its opposite use.");

        var repaired = false;
        var pending = new Queue<int>();
        var visited = new bool[uses.Length];
        visited[0] = true;
        pending.Enqueue(0);
        while (pending.TryDequeue(out var i))
        {
            if (adjacency[i] is not { } neighbors)
                continue;
            foreach (var (neighbor, oppositeSide) in neighbors)
            {
                var reversed = uses[i].IsReversed ^ oppositeSide;
                if (visited[neighbor])
                {
                    if (uses[neighbor].IsReversed != reversed)
                        throw new StepGeometryException(id, "The closed shell has inconsistent edge directions.");
                    continue;
                }
                visited[neighbor] = true;
                repaired |= uses[neighbor].IsReversed != reversed;
                uses[neighbor] = uses[neighbor] with { IsReversed = reversed };
                pending.Enqueue(neighbor);
            }
        }
        if (visited.Any(static seen => !seen))
            throw new StepGeometryException(id, "A closed shell must form one connected face component.");
        return repaired;
    }

    private readonly record struct StepShellDefinition(ulong Id, bool IsClosed, bool IsReversed, ImmutableArray<ulong> FaceIds);
    private sealed record StepFaceDefinition(ulong Id, ulong SupportId, StepFaceBounds Bounds, bool ImplicitPlane,
        bool Reversed, bool ShellFlip);
    private sealed record PreparedStepFace(ulong Id, ulong SupportId, ISurface3d Surface, StepFaceBounds Bounds,
        bool ImplicitPlane, bool Reversed, bool ShellFlip, StepFaceSeam? Seam)
    {
        internal AnalyticFaceChart? Chart { get; init; }
    }
}
