using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

/// <summary>Maps portable B-rep data to kernel snapshots and back.</summary>
public static partial class BrepConverter
{
    /// <summary>Copies the geometry and topology to a portable record.</summary>
    /// <remarks>Opposite uses of a closed shell can share one shell record. Loop, face, edge and vertex indices keep their order.</remarks>
    /// <exception cref="ArgumentException">An edge's spline form does not match its circle or ellipse label.</exception>
    /// <exception cref="ArithmeticException">A finite line edge exceeds the available precision or its model tolerance.</exception>
    /// <exception cref="NotSupportedException">A support curve cannot be represented by the current record version.</exception>
    public static BrepRecord ToRecord(Brep body) => ToRecordCore(body, includeRadialUses: false);

    /// <summary>Copies the body with an explicit primary occurrence and radial cycle for every edge.</summary>
    /// <param name="body">The snapshot to export.</param>
    /// <returns>A record retaining the snapshot's entity indices and edge occurrences.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentException">An edge's spline form does not match its circle or ellipse label.</exception>
    /// <exception cref="ArithmeticException">A finite line edge exceeds the available precision or its model tolerance.</exception>
    /// <exception cref="NotSupportedException">A support curve has no portable representation.</exception>
    public static BrepRecord ToRecordWithRadialUses(Brep body) => ToRecordCore(body, includeRadialUses: true);

    /// <summary>Attaches an exact spline form to an analytic edge and converts its modeled interval to the form's parameters.</summary>
    /// <remarks>
    /// Lines retain their parameters. Circle and ellipse edges use the rational quarter-arc parameterization.
    /// Existing forms are retained. A caller assembling a face supplies its UV trim in the same modeled interval.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The edge is null.</exception>
    /// <exception cref="ArgumentException">The bare curve is unsupported, collapsed, or has an invalid interval.</exception>
    /// <exception cref="ArithmeticException">The spline or its interval exceeds the available precision.</exception>
    public static EdgeRecord WithAnalyticEdgeForm(EdgeRecord edge)
    {
        ArgumentNullException.ThrowIfNull(edge);
        if (edge.CurveLabel is not null)
            return edge;
        if (!(edge.Start < edge.End) || !double.IsFinite(edge.Start) || !double.IsFinite(edge.End))
            throw new ArgumentException("The edge interval must be finite and increasing.", nameof(edge));
        if (edge.Curve is not (SegmentRecord or CircleRecord or EllipseRecord))
            throw new ArgumentException("The edge must describe a line, circle, or ellipse.", nameof(edge));

        var analytic = ReadCurve(edge.Curve);
        var interval = new ParameterInterval(edge.Start, edge.End);
        (ICurve3d Curve, ParameterInterval Interval) form = analytic switch
        {
            Circle3d circle => ConicSplineForm.Create(circle, edge.Start, edge.End),
            Ellipse3d ellipse => ConicSplineForm.Create(ellipse, edge.Start, edge.End),
            LineSegment3d segment when segment.Start != segment.End => (segment.ToBSplineCurve(interval), interval),
            LineSegment3d => throw new ArgumentException("The line label must have distinct endpoints.", nameof(edge)),
            _ => throw new ArgumentException("The edge must describe a line, circle, or ellipse.", nameof(edge)),
        };
        ValidateConicForm(form.Curve, analytic);
        return edge with { Curve = WriteCurve(form.Curve), CurveLabel = edge.Curve, Start = form.Interval.Min, End = form.Interval.Max };
    }

    /// <summary>Attaches an exact form, aligning circular edges to the supplied adjacent face charts.</summary>
    /// <param name="edge">The analytic edge with its original parameters and topological fields.</param>
    /// <param name="adjacentFaces">The face charts selected for this edge, in priority order.</param>
    /// <param name="tolerance">The finite nonnegative model distance for matching a circle to a face axis or tube.</param>
    /// <returns>The edge with its spline form and modeled parameters. Existing forms are retained.</returns>
    /// <exception cref="ArgumentException">The original analytic edge or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The resulting control net or interval exceeds the available precision.</exception>
    public static EdgeRecord WithAnalyticEdgeForm(EdgeRecord edge, IReadOnlyList<AnalyticFaceChart> adjacentFaces, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(edge);
        ArgumentNullException.ThrowIfNull(adjacentFaces);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (edge.CurveLabel is null && edge.Curve is CircleRecord c &&
            SurfaceChartAlignment.TryAlignCircle((Circle3d)ReadCurve(c), adjacentFaces, tolerance, out var aligned, out var shift))
            edge = edge with { Curve = WriteCurve(aligned), Start = edge.Start + shift, End = edge.End + shift };
        return WithAnalyticEdgeForm(edge);
    }

    /// <summary>Creates a portable face retaining an analytic label, exact spline, and modeled rectangle.</summary>
    /// <param name="form">The analytic surface form and its parameter chart.</param>
    /// <param name="loops">The indices of the face loops. Their trims use the spline's UV parameterization.</param>
    /// <param name="firstSideIsReversed">Whether the first face use runs against the chart orientation.</param>
    /// <param name="massAttribute">The optional density and thickness.</param>
    /// <exception cref="ArgumentNullException">The form is null.</exception>
    public static FaceRecord CreateAnalyticFace(SurfaceSplineForm form, ImmutableArray<int> loops,
        bool firstSideIsReversed = false, MassAttributeRecord? massAttribute = null)
    {
        ArgumentNullException.ThrowIfNull(form);
        var domain = form.ModeledDomain;
        return new(SurfaceConverter.WriteSpline(form.Spline), loops, firstSideIsReversed, massAttribute)
        {
            SurfaceLabel = WriteLabel(form.Label),
            ModeledDomain = new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y),
        };
    }

    /// <summary>Recovers a portable UV trim from an edge record's modeled spatial curve.</summary>
    /// <param name="surface">The surface used for the trim's UV coordinates.</param>
    /// <param name="edge">The edge record, including the modeled rather than the label's interval.</param>
    /// <param name="parameterCurve">The UV spline in the modeled edge parameters on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance, at most 1000 model units.</param>
    /// <param name="faceDomain">An optional chart rectangle used to select a surface preimage.</param>
    /// <returns>True when the edge has a verified closed-form UV curve.</returns>
    /// <exception cref="ArgumentNullException">The surface or edge is null.</exception>
    /// <exception cref="ArgumentException">The edge geometry, interval, tolerance, or chart rectangle is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface or edge geometry has no supported representation.</exception>
    public static bool TryRecoverExactParameterCurve(ISurface3d surface, EdgeRecord edge,
        [NotNullWhen(true)] out UvCurveRecord? parameterCurve, double tolerance = 1e-7, Bounds2d? faceDomain = null)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(edge);
        if (!(edge.Start < edge.End))
            throw new ArgumentException("The modeled edge interval must be increasing.", nameof(edge));
        var spatial = ReadEdge(edge);
        parameterCurve = SurfaceParameterCurves.TryRecoverExact(surface, new(spatial.Curve, spatial.Interval),
            out var trim, tolerance, faceDomain) ? UvCurveConverter.ToRecord(trim) : null;
        return parameterCurve is not null;
    }

    private static BrepRecord ToRecordCore(Brep body, bool includeRadialUses)
    {
        ArgumentNullException.ThrowIfNull(body);
        var vertices = body.Vertices.ToArray().Select(vertex => new VertexRecord(Write(vertex.Point),
            vertex.MassAttribute is { } mass ? new(mass.Density, mass.Radius) : null)
        {
            Tolerance = vertex.Tolerance,
        }).ToImmutableArray();
        var edges = ImmutableArray.CreateBuilder<EdgeRecord>(body.Edges.Length);
        for (var index = 0; index < body.Edges.Length; index++)
        {
            var spatial = body.Edges[index];
            // A free hyperbolic branch can use its rational spline parameterization without changing a face trim.
            if (spatial.Curve is Hyperbola3d hyperbola && body.GetRadialEdgeUses(new(index)).IsEmpty)
                spatial = spatial with { Curve = hyperbola.WithDomain(spatial.Interval).ToBSplineCurve() };
            var edge = WriteEdge(spatial, body.Tolerance);
            if (includeRadialUses || body.GetAuthoredRadialUses(index) is not null)
            {
                var radial = body.GetRadialEdgeUses(new(index));
                var uses = ImmutableArray.CreateBuilder<EdgeUseReferenceRecord>(radial.Length);
                foreach (var use in radial)
                    uses.Add(new(use.Face.Index, use.LoopIndex, use.TrimIndex, use.IsUpper));
                edge = edge with { Uses = uses.MoveToImmutable() };
            }
            edges.Add(edge);
        }
        var loops = body.Loops.ToArray().Select(WriteLoop).ToImmutableArray();
        var setbackFills = new Dictionary<SetbackFillDefinition3d, SetbackFillRecord>();
        var faces = body.Faces.ToArray().Select(face => WriteFace(face, setbackFills)).ToImmutableArray();
        var shellRecords = new List<ShellRecord>();
        var firstRegions = new List<int>();
        var paired = new HashSet<int>();
        var regions = ImmutableArray.CreateBuilder<RegionRecord>(body.Regions.Length);
        ImmutableDictionary<BrepRegionId, BrepShellId>? outerShells = null;
        for (var regionIndex = 0; regionIndex < body.Regions.Length; regionIndex++)
        {
            var region = body.Regions[regionIndex];
            var uses = ImmutableArray.CreateBuilder<ShellUseRecord>(region.Shells.Length);
            foreach (var id in region.Shells)
            {
                var shell = body.GetShell(id);
                var facesOnShell = shell.AuthoredFaces.ToArray().Select(use => new FaceUseRecord(use.Face.Index, use.IsReversed)).ToImmutableArray();
                var opposite = facesOnShell.Select(use => use with { IsReversed = !use.IsReversed }).ToImmutableArray();
                var wires = shell.WireEdges.ToArray().Select(id => id.Index).ToImmutableArray();
                var other = -1;
                if (!facesOnShell.IsEmpty)
                    for (var index = 0; index < shellRecords.Count; index++)
                        if (firstRegions[index] != regionIndex && !paired.Contains(index) &&
                            shellRecords[index].WireEdges.AsSpan().SequenceEqual(wires.AsSpan()) &&
                            shellRecords[index].Faces.AsSpan().SequenceEqual(opposite.AsSpan()))
                        {
                            other = index;
                            break;
                        }
                if (other >= 0)
                {
                    paired.Add(other);
                    uses.Add(new(other, true));
                }
                else
                {
                    uses.Add(new(shellRecords.Count, false));
                    shellRecords.Add(new(facesOnShell, wires)
                    {
                        Vertex = shell.Vertex?.Index,
                    });
                    firstRegions.Add(regionIndex);
                }
            }
            if (!region.IsExterior && uses.Count > 1 &&
                (outerShells ??= body.GetOuterShells()).TryGetValue(new(regionIndex), out var outer))
            {
                var position = region.Shells.IndexOf(outer);
                if (position > 0)
                {
                    var use = uses[position];
                    uses.RemoveAt(position);
                    uses.Insert(0, use);
                }
            }
            regions.Add(new(region.IsExterior, !region.IsExterior && region.IsVoid, uses.MoveToImmutable()));
        }
        return new(BrepRecord.CurrentVersion, vertices, edges.MoveToImmutable(), loops, faces, [.. shellRecords], regions.MoveToImmutable())
            { Tolerance = body.Tolerance == Brep.DefaultTolerance ? null : body.Tolerance };
    }

    /// <summary>Constructs a kernel snapshot from a versioned record.</summary>
    /// <remarks>Completes compact sheets and repairs individually certified, reversed cavity sides.</remarks>
    /// <exception cref="ArgumentException">The record has invalid structure or geometry data.</exception>
    /// <exception cref="NotSupportedException">A curve record has an unsupported representation.</exception>
    public static Brep ToKernel(BrepRecord record) => ToKernel(record, validateTopology: false);

    /// <summary>Constructs a kernel snapshot with an optional complete topology check.</summary>
    /// <param name="record">The portable B-rep.</param>
    /// <param name="validateTopology">Whether to require closed loops and consistent shell and region incidence.</param>
    /// <returns>The reconstructed snapshot.</returns>
    /// <remarks>Valid compact open face shells receive their implied opposite sides in the snapshot.
    /// Imported cavity sides are corrected only when their enclosed volumes have the same certified
    /// sign as the material region’s outer shell. Reversing the entire body preserves their relative signs.
    /// Circle and ellipse edge labels are checked against their full spline forms during import.
    /// A ball-patch label is kept when the face form and every spatial boundary curve certify its sphere.
    /// A face whose ball label cannot be certified keeps its spline chart and trims.
    /// A face carrying a procedural definition must pass the form-deviation certificate.</remarks>
    /// <exception cref="ArgumentException">The requested checks found invalid geometry data or topology.</exception>
    /// <exception cref="NotSupportedException">A curve record has an unsupported representation.</exception>
    public static Brep ToKernel(BrepRecord record, bool validateTopology) =>
        ToKernelCore(record, validateTopology, allowVertexOnlyFaces: false, orientCavities: true);

    // STEP and CAD IR decide their source shells' winding before publishing a record.
    internal static Brep ReadUnorientedKernel(BrepRecord record, bool validateTopology = false) =>
        ToKernelCore(record, validateTopology, allowVertexOnlyFaces: false);

    internal static Brep ToKernelForFaceHealing(BrepRecord record) =>
        ToKernelCore(record, validateTopology: false, allowVertexOnlyFaces: true);

    private static Brep ToKernelCore(BrepRecord record, bool validateTopology, bool allowVertexOnlyFaces,
        bool orientCavities = false)
    {
        ArgumentNullException.ThrowIfNull(record);
        if (validateTopology)
            record.ValidateTopology();
        else
            record.ValidateStructure(allowVertexOnlyFaces);
        var vertices = record.Vertices.Select(vertex => new BrepVertex(Read(vertex.Point))
        {
            MassAttribute = vertex.MassAttribute is { } mass ? new(mass.Density, mass.Dimension) : null,
            Tolerance = vertex.Tolerance,
        }).ToArray();
        var edges = record.Edges.Select(ReadEdge).ToArray();
        var loops = record.Loops.Select(loop => new BrepLoop(loop.Trims.Select(ReadTrim).ToArray(),
            loop.Vertex is int vertex ? new BrepVertexId(vertex) : null)).ToArray();
        var setbackFills = new SurfaceConverter.SetbackFillImports();
        var faces = record.Faces.Select((face, index) => ReadFace(face, index, loops, edges, setbackFills)).ToArray();
        var implicitSheetSides = allowVertexOnlyFaces ? null : FindImplicitOpenSheetSides(record, validateTopology);
        var shells = new List<BrepShell>();
        var regions = new BrepRegion[record.Regions.Length];
        for (var index = 0; index < regions.Length; index++)
        {
            var region = record.Regions[index];
            var ids = new BrepShellId[region.Shells.Length];
            for (var side = 0; side < ids.Length; side++)
            {
                var use = region.Shells[side];
                var shell = record.Shells[use.Shell];
                ids[side] = new(shells.Count);
                shells.Add(new(new(index), ReadShellFaceUses(shell, use.IsReversed, implicitSheetSides),
                    shell.WireEdges.Select(edge => new BrepEdgeId(edge)).ToArray(),
                    shell.Vertex is int vertex ? new BrepVertexId(vertex) : null, shell.Faces.Length));
            }
            regions[index] = new(region.IsExterior, ids, region.IsVoid);
        }
        var radial = record.Edges.Any(edge => edge.Uses.HasValue) ? record.Edges.Select(ReadRadialUses).ToArray() : null;
        var body = new Brep(vertices, edges, loops, faces, [.. shells], regions, radial, tolerance: record.Tolerance ?? Brep.DefaultTolerance);
        return orientCavities && CorrectCavitySides(record, body) is { } oriented
            ? new(vertices, edges, loops, faces, oriented, regions, radial, tolerance: body.Tolerance)
            : body;
    }

    private static BrepEdgeUseReference[]? ReadRadialUses(EdgeRecord edge) => edge.Uses is { } uses
        ? uses.Select(use => new BrepEdgeUseReference(new(use.Face), use.LoopIndex, use.TrimIndex, use.IsUpper)).ToArray()
        : null;

    private static FaceRecord WriteFace(BrepFace face, Dictionary<SetbackFillDefinition3d, SetbackFillRecord> setbackFills)
    {
        var loops = face.Loops.ToArray().Select(id => id.Index).ToImmutableArray();
        MassAttributeRecord? mass = face.MassAttribute is { } attribute ? new(attribute.Density, attribute.Thickness) : null;
        FaceDomainRecord? domain = face.ModeledDomain is { } bounds ? new(bounds.Min.X, bounds.Min.Y, bounds.Max.X, bounds.Max.Y) : null;
        var blend = face.ProceduralBlend is { } procedural
            ? new ProceduralBlendFaceRecord(SurfaceConverter.WriteBlendDefinition(procedural.Definition),
                procedural.FormDeviationBound, SurfaceConverter.WriteBlendMap(procedural.ParameterMap))
                { HasSectionContinuation = procedural.HasSectionContinuation }
            : null;
        var draft = face.DraftedSurface is { } drafted ? SurfaceConverter.WriteDraftFaceDefinition(drafted) : null;
        return face.Plane is { } plane
            ? FaceRecord.FromPlane(SurfaceConverter.WritePlane(plane), domain!.Value, loops, face.FirstSideIsReversed, mass)
                with { ProceduralBlend = blend, Draft = draft, Tolerance = face.Tolerance }
            : new FaceRecord(SurfaceConverter.WriteSpline(face.NurbsForm), loops, face.FirstSideIsReversed, mass)
        {
            ModeledDomain = domain,
            NativeRationalForm = NativeRationalSplines.TryGetValue(face.NurbsForm, out var retained) ? retained : null,
            SurfaceLabel = face.SurfaceLabel is { } label ? WriteLabel(label, setbackFills) : null,
            ExactRoundDefinition = face.SurfaceLabel is CylinderFaceLabel { RoundDefinition: { } exact } cylinder &&
                face.ProceduralBlend is null && face.ScrewSweepDefinition is null && face.NativeScrewProvenance is null && face.DraftedSurface is null &&
                ExactRoundBuilder.CertifyCylindricalRoundDefinition(cylinder, face.Surface) ? WriteExactRound(exact) : null,
            ProceduralBlend = blend,
            ScrewSweep = ScrewSweepDefinitionConverter.Write(face.ScrewSweepDefinition),
            NativeScrewSweepProvenance = NativeScrewSweepProvenanceConverter.Write(face.NativeScrewProvenance),
            Draft = draft,
            Tolerance = face.Tolerance,
        };
    }

    private static BrepFace ReadFace(FaceRecord face, int index, BrepLoop[] boundary, BrepEdge[] edges,
        SurfaceConverter.SetbackFillImports setbackFills)
    {
        var loops = face.Loops.Select(index => new BrepLoopId(index)).ToArray();
        BrepFaceMassAttribute? mass = face.MassAttribute is { } attribute ? new(attribute.Density, attribute.Dimension) : null;
        Bounds2d? domain = face.ModeledDomain is { } bounds ? new Bounds2d(bounds.UStart, bounds.VStart, bounds.UEnd, bounds.VEnd) : null;
        BrepFace result;
        if (face.Plane is { } plane)
            result = new(SurfaceConverter.ReadPlane(plane), domain!.Value, loops, face.FirstSideIsReversed, mass);
        else
        {
            var form = SurfaceConverter.ReadSpline(face.Surface!);
            if (face.NativeRationalForm is { } raw && MatchesNativeProjection(raw, face.Surface!))
                NativeRationalSplines.Add(form, raw);
            var label = face.SurfaceLabel is { } definition ? ReadLabel(definition, setbackFills) : null;
            if (label is BallPatchLabel ball &&
                (!BallPatchSurface3d.TryCreate(form, ball, out var patch) || !BallBoundaryMatches(patch, loops, boundary, edges)))
                label = null;
            if (label is MixedCornerFaceLabel corner)
            {
                try
                {
                    corner.Definition.CertifyForm(form);
                }
                catch (Exception error) when (error is ArgumentException or ArithmeticException)
                {
                    throw new ArgumentException($"The mixed corner definition could not be adopted on face {index}.", nameof(face), error);
                }
            }
            if (label is SetbackCornerFaceLabel setback)
            {
                try
                {
                    setback.CertifyForm(form);
                }
                catch (Exception error) when (error is ArgumentException or ArithmeticException)
                {
                    throw new ArgumentException($"The setback corner definition could not be adopted on face {index}.", nameof(face), error);
                }
            }
            if (label is SectionBlendDefinition section)
                section.CertifyForm(form);
            if (label is WeldBeadSectionDefinition weld && !weld.Certifies(form))
                throw new ArgumentException($"The weld section definition could not be certified on face {index}.", nameof(face));
            if (label is OffsetFaceDefinition offset && !offset.CertifyForm(form))
                throw new ArgumentException($"The offset definition could not be certified on face {index}.", nameof(face));
            result = new(form, loops, face.FirstSideIsReversed, mass, domain, label);
            if (face.ExactRoundDefinition is { } exact)
            {
                if (label is not CylinderFaceLabel cylinder)
                    throw new ArgumentException("An analytic round definition requires a cylinder label.", nameof(face));
                var marked = cylinder with { RoundDefinition = ReadExactRound(exact) };
                if (!ExactRoundBuilder.CertifyCylindricalRoundDefinition(marked, result.Surface))
                    throw new ArgumentException($"The analytic round definition could not be certified on face {index}.", nameof(face));
                result = result.WithSurfaceLabel(marked);
            }
        }
        result = result.WithTolerance(face.Tolerance);
        if (face.ScrewSweep is { } screw)
            return ScrewSweepDefinitionConverter.Adopt(result, screw);
        if (face.Draft is { } draft)
        {
            try
            {
                if (face.ProceduralBlend is not null)
                    throw new ArgumentException("A face supplies one construction rule.", nameof(face));
                return SurfaceConverter.ReadDraftFaceDefinition(result, draft);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException)
            {
                throw new ArgumentException($"The draft definition could not be adopted on face {index}.", nameof(face), error);
            }
        }
        if (face.ProceduralBlend is not { } blend)
            return face.NativeScrewSweepProvenance is { } nativeScrew
                ? NativeScrewSweepProvenanceConverter.Restore(result, face, nativeScrew)
                : result;
        try
        {
            return result.WithProceduralBlend(SurfaceConverter.BuildBlendDefinition(blend.Definition), blend.FormDeviationBound,
                SurfaceConverter.ReadBlendMap(blend.Map), blend.HasSectionContinuation);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            throw new ArgumentException($"The procedural definition could not be adopted on face {index}.", nameof(face), error);
        }
    }

    private static bool BallBoundaryMatches(BallPatchSurface3d patch, BrepLoopId[] loopIds,
        BrepLoop[] loops, BrepEdge[] edges)
    {
        var certified = new HashSet<BrepEdgeId>();
        foreach (var id in loopIds)
        foreach (var use in loops[id.Index].Edges)
            if (certified.Add(use.Edge) && !patch.IsCurveOnSphere(edges[use.Edge.Index].Curve))
                return false;
        return true;
    }

    private static SurfaceRecord WriteLabel(IBrepFaceLabel label, Dictionary<SetbackFillDefinition3d, SetbackFillRecord>? setbackFills = null) => label switch
    {
        SectionBlendDefinition section => SurfaceConverter.ToRecord(section),
        MixedCornerFaceLabel corner => SurfaceConverter.WriteMixedCornerDefinition(corner.Definition),
        SetbackCornerFaceLabel setback => SurfaceConverter.WriteSetbackDefinition(setback, setbackFills),
        CylinderFaceLabel cylinder => new CylinderSurfaceRecord(Write(cylinder.Frame), cylinder.Radius),
        ConeFaceLabel cone => new ConeSurfaceRecord(Write(cone.Frame), cone.RadiusAtOrigin, cone.HalfAngleRadians),
        SphereFaceLabel sphere => new SphereSurfaceRecord(Write(sphere.Frame), sphere.Radius),
        BallPatchLabel ball => SurfaceConverter.ToRecord(ball),
        TorusFaceLabel torus => new TorusSurfaceRecord(Write(torus.Frame), torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
        RevolutionFaceLabel revolution => SurfaceConverter.ToRecord(revolution.Revolution),
        LinearExtrusionFaceLabel extrusion => WriteExtrusionLabel(extrusion),
        ExactRoundFaceLabel round => WriteExactRound(round),
        WeldBeadSectionDefinition weld => WeldBeadDefinitionConverter.ToRecord(weld),
        OffsetFaceDefinition offset => SurfaceConverter.ToRecord(offset),
        _ => throw new NotSupportedException($"Unsupported face label {label.GetType().Name}."),
    };

    private static LinearExtrusionSurfaceRecord WriteExtrusionLabel(LinearExtrusionFaceLabel label)
    {
        var domain = label.AnalyticDomain;
        return ((LinearExtrusionSurfaceRecord)SurfaceConverter.ToRecord(label.Extrusion)) with
        {
            AnalyticDomain = new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y),
            SplineAxesSwapped = label.SplineAxesSwapped,
        };
    }

    /// <summary>Reads a surface definition as a face label carried alongside an independent form.</summary>
    /// <param name="label">The validated portable surface label.</param>
    /// <returns>The converted label, including limiting cones and tori.</returns>
    /// <exception cref="ArgumentNullException">The label is null.</exception>
    /// <exception cref="NotSupportedException">The definition cannot act as a separate label.</exception>
    public static IBrepFaceLabel ToFaceLabel(SurfaceRecord label)
    {
        ArgumentNullException.ThrowIfNull(label);
        return ReadLabel(label);
    }

    private static IBrepFaceLabel ReadLabel(SurfaceRecord label, SurfaceConverter.SetbackFillImports? setbackFills = null) => label switch
    {
        SectionBlendDefinitionRecord section => SurfaceConverter.ToSectionBlendDefinition(section),
        MixedCornerDefinitionRecord corner => new MixedCornerFaceLabel(SurfaceConverter.ReadMixedCornerDefinition(corner)),
        SetbackCornerDefinitionRecord setback => SurfaceConverter.ReadSetbackDefinition(setback, setbackFills),
        CylinderSurfaceRecord cylinder => new CylinderFaceLabel(ReadFrame(cylinder.Frame), cylinder.Radius),
        ConeSurfaceRecord cone => new ConeFaceLabel(ReadFrame(cone.Frame), cone.RadiusAtOrigin, cone.HalfAngleRadians),
        SphereSurfaceRecord sphere => new SphereFaceLabel(ReadFrame(sphere.Frame), sphere.Radius),
        BallPatchSurfaceRecord ball => SurfaceConverter.ToBallPatch(ball),
        TorusSurfaceRecord torus => new TorusFaceLabel(ReadFrame(torus.Frame), torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
        PlacedRevolutionSurfaceRecord revolution => new RevolutionFaceLabel((PlacedRevolutionSurface3d)SurfaceConverter.ToKernel(revolution)),
        LinearExtrusionSurfaceRecord { AnalyticDomain: { } domain } extrusion =>
            new LinearExtrusionFaceLabel((LinearExtrusionSurface3d)SurfaceConverter.ToKernel(extrusion),
                new(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd), extrusion.SplineAxesSwapped),
        ExactRoundSurfaceRecord round => ReadExactRound(round),
        WeldBeadSectionDefinitionRecord weld => WeldBeadDefinitionConverter.ToKernel(weld),
        OffsetFaceDefinitionRecord offset => SurfaceConverter.ReadOffsetFaceDefinition(offset),
        _ => throw new NotSupportedException($"Unsupported surface label {label.GetType().Name}."),
    };

    private static LoopRecord WriteLoop(BrepLoop loop)
    {
        if (loop.Vertex is { } vertex)
            return LoopRecord.FromVertex(vertex.Index);
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(loop.TrimCount);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            var source = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
            var curve = source is ICurve2d uv ? UvCurveConverter.ToRecord(uv) : WriteCurve(source);
            trims.Add(new(trim.Edge?.Index, trim.SingularVertex?.Index, trim.IsReversed, curve)
            {
                ParameterInterval = trim.ParameterCurve is BoundedUvCurve window ? new(window.DomainStart, window.DomainEnd) : null,
            });
        }
        return new(trims.MoveToImmutable());
    }

    private static BrepTrim ReadTrim(TrimRecord trim)
    {
        var source = trim.ParameterCurve is UvCurveRecord uv
            ? (ICurve3d)UvCurveConverter.ReadCurve(uv)
            : ReadCurve(trim.ParameterCurve);
        var curve = trim.ParameterInterval is { } interval
            ? new BoundedUvCurve(source, new(interval.Start, interval.End))
            : source;
        return new(trim.Edge is int edge ? new(edge) : null, trim.SingularVertex is int vertex ? new(vertex) : null,
            trim.IsReversed, curve);
    }

    private static EdgeRecord WriteEdge(BrepEdge edge, double bodyTolerance)
    {
        ValidateConicForm(edge.Curve, edge.CurveLabel);
        var geometry = edge.Curve is CircularArc3d arc ? (ICurve3d)arc.Circle : edge.Curve;
        if (geometry is LineSegment3d { } segment && edge.IsNativeBareLine is true && edge.Interval != new ParameterInterval(0, 1))
        {
            // SolidCore exports the original line at zero and one. Match the native
            // record reader's bounded form without changing that kernel carrier.
            var segmentBasis = new SegmentRecord(Write(segment.Start), Write(segment.End));
            var low = edge.Interval.Min;
            var high = edge.Interval.Max;
            var a = Read(NativeEdgeCarrierRecord.EvaluateBasis(segmentBasis, low));
            var b = Read(NativeEdgeCarrierRecord.EvaluateBasis(segmentBasis, high));
            geometry = new BSplineCurve(1, [a, b], [low, low, high, high]);
        }
        else if (geometry is Line3d lineCarrier)
        {
            var bounded = lineCarrier.GetSplinePart(edge.Interval);
            // Degree-one basis derivatives take the reciprocal of the knot span.
            if (!double.IsFinite(1d / edge.Interval.Length) || bounded.ControlPoints[0] == bounded.ControlPoints[1] ||
                !FitsBoundedLineEvaluator(lineCarrier, edge.Interval, bounded, Math.Max(bodyTolerance, edge.Tolerance)))
                throw new ArithmeticException("The bounded line spline cannot retain the edge clock within its model tolerance.");
            geometry = bounded;
        }
        var record = new EdgeRecord(WriteCurve(geometry), edge.Interval.Min, edge.Interval.Max, edge.StartVertex?.Index, edge.EndVertex?.Index,
            edge.RayTraversalIsReversed, edge.MassAttribute is { } mass ? new(mass.Density, mass.Radius) : null)
        {
            CurveLabel = edge.CurveLabel is { } label ? WriteCurve(label) : null,
            Tolerance = edge.Tolerance,
        };
        if (edge.IsNativeBareLine is not { } bareLine)
            return record;
        var basis = edge.NativeLineBasis is { } line ? new SegmentRecord(Write(line.Start), Write(line.End)) : null;
        return record with
        {
            NativeCarrier = NativeEdgeCarrierRecord.Capture(record, bareLine ? NativeEdgeCarrierKind.BareLine : NativeEdgeCarrierKind.Spline,
                basis),
        };
    }

    private static bool FitsBoundedLineEvaluator(Line3d line, ParameterInterval interval, BSplineCurve spline, double tolerance)
    {
        // Use the exact affine line as a common reference. The source multiply/add error
        // bounds each stored endpoint and the source evaluation at every interior parameter.
        var lineScale = ((RoundedInterval)line.Direction.MaximumMagnitude).TightMultiply(interval.MaximumMagnitude)
            .TightAdd(line.Origin.MaximumMagnitude);
        var lineError = lineScale.TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(2))).TightAdd(4 * double.Epsilon);

        // The degree-one evaluator forms each basis from two knot differences and a division,
        // then multiplies by the controls and adds. A subnormal knot difference of represented
        // parameters is exact. The sixth rounding unit covers quotient underflow before scaling.
        var controlScale = ((RoundedInterval)spline.ControlPoints[0].MaximumMagnitude)
            .TightAdd(spline.ControlPoints[1].MaximumMagnitude);
        var splineError = controlScale.TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(6)))
            .TightAdd(8 * double.Epsilon);

        // Bounding all three components by their common bound also bounds their Euclidean norm.
        var gap = lineError.TightMultiply(2).TightAdd(splineError).TightMultiply(3);
        return gap.IsFinite && double.IsFinite(tolerance) && gap.High <= tolerance;
    }

    private static BrepEdge ReadEdge(EdgeRecord edge)
    {
        if (!(edge.Tolerance >= 0 && double.IsFinite(edge.Tolerance)))
            throw new ArgumentOutOfRangeException(nameof(edge), "The edge tolerance must be finite and nonnegative.");
        var curve = ReadCurve(edge.Curve);
        if (curve is not (Circle3d or Ellipse3d) && (edge.Start < curve.DomainStart || edge.End > curve.DomainEnd))
            throw new ArgumentException("The edge interval is outside its curve domain.", nameof(edge));
        var label = edge.CurveLabel is { } definition ? ReadCurve(definition) : null;
        ValidateConicForm(curve, label);
        var geometry = new BrepEdge(curve, new(edge.Start, edge.End), edge.StartVertex is int start ? new(start) : null,
            edge.EndVertex is int end ? new(end) : null)
        {
            CurveLabel = label,
            Tolerance = edge.Tolerance,
            RayTraversalIsReversed = edge.IsRayTraversalReversed,
            MassAttribute = edge.MassAttribute is { } mass ? new(mass.Density, mass.Dimension) : null,
        };
        return edge.NativeCarrier is { } native && native.TryRead(edge, out var basis)
            ? geometry.WithNativeCarrier(native.Kind == NativeEdgeCarrierKind.BareLine,
                basis is null ? null : new LineSegment3d(Read(basis.Start), Read(basis.End))) : geometry;
    }

    private static void ValidateConicForm(ICurve3d curve, ICurve3d? label)
    {
        var agreement = label switch
        {
            Circle3d circle => HomogeneousBSplineCurve.ClassifyNativeConicForm(curve, circle.Frame, circle.Radius, circle.Radius),
            Ellipse3d ellipse => HomogeneousBSplineCurve.ClassifyNativeConicForm(curve, ellipse.Frame, ellipse.XRadius, ellipse.YRadius),
            _ => HomogeneousBSplineCurve.ConicFormAgreement.Matched,
        };
        if (agreement != HomogeneousBSplineCurve.ConicFormAgreement.Matched)
            throw new ArgumentException("The spline form must lie on the conic label and traverse it anticlockwise by up to one turn.");
    }

    internal static CurveRecord WriteCurve(ICurve3d curve) => curve switch
    {
        BSplineCurve spline => WriteSplineCurve(spline),
        SurfaceIsoCurve3d iso => WriteCurve(iso.ToBSplineCurve()),
        CurveOnSurface trace when trace.TryExtractExactIsoparametricCurve(new(trace.DomainStart, trace.DomainEnd), out var exact) =>
            WriteCurve(exact),
        CurveOnSurface trace => WriteSurfaceTrace(trace),
        LineSegment3d segment => new SegmentRecord(Write(segment.Start), Write(segment.End)),
        NormalizedCurveSpan span => WriteNormalizedSpan(span),
        Circle3d circle => new CircleRecord(Write(circle.Center), Write(circle.Frame.XAxis), Write(circle.Frame.YAxis), circle.Radius),
        Parabola3d parabola => WriteCurve(parabola.ToBSplineCurve()),
        Ellipse3d ellipse => new EllipseRecord(Write(ellipse.Center), Write(ellipse.Frame.XAxis), Write(ellipse.Frame.YAxis),
            ellipse.XRadius, ellipse.YRadius),
        Polyline3d polyline => new PolylineRecord(Write(polyline.Points)),
        HomogeneousBSplineCurve spline => new HomogeneousSplineCurveRecord(spline.Degree, Write(spline.ControlPoints), [.. spline.Knots]),
        SurfaceIntersectionCurve3d trace => new SurfaceIntersectionCurveRecord(SurfaceConverter.ToRecord(trace.FirstSurface),
            SurfaceConverter.ToRecord(trace.SecondSurface), WriteCurve(trace.Leader), trace.Tolerance),
        _ => throw new NotSupportedException($"The record version does not support {curve.GetType().Name}."),
    };

    private static SplineCurveRecord WriteSplineCurve(BSplineCurve spline) =>
        new(spline.Degree, Write(spline.ControlPoints), [.. spline.Knots], [.. spline.Weights]);

    private static CurveOnSurfaceRecord WriteSurfaceTrace(CurveOnSurface trace)
    {
        var domain = trace.SurfaceDomain;
        return new(SurfaceConverter.WriteSpline(trace.Surface), WriteSplineCurve(trace.ParameterCurve),
            new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y), trace.ContinuesEndSpans, trace.UsesStoredUv);
    }

    private static CurveRecord WriteNormalizedSpan(NormalizedCurveSpan span)
    {
        var (source, interval, reversed) = span.ReadSourceWindow();
        switch (source)
        {
            case SurfaceIsoCurve3d iso:
                var section = iso.ToBSplineCurve(interval);
                return WriteCurve((reversed ? section.Reverse() : section).Reparameterize(new(0, 1)));
            case LineSegment3d:
                return new SegmentRecord(Write(span.EvaluateJet(0, SplineKnotSide.Right).Position),
                    Write(span.EvaluateJet(1, SplineKnotSide.Left).Position));
            case BSplineCurve curve:
                var cut = curve.Extract(interval);
                return WriteCurve((reversed ? cut.Reverse() : cut).Reparameterize(new(0, 1)));
            case BSplineCurve2d uv:
                return WriteUv(Extract(uv.EmbeddedCurve), polynomial: true);
            case HomogeneousBSplineCurve2d uv:
                return WriteUv(Extract(uv.EmbeddedCurve), polynomial: false);
            case HomogeneousBSplineCurve curve:
                var form = Extract(curve);
                return new HomogeneousSplineCurveRecord(form.Degree, Write(form.ControlPoints), [.. ReadKnots(form)]);
            default:
                throw new NotSupportedException($"The record version does not support a bounded span of {source.GetType().Name}.");
        }

        HomogeneousBSplineCurve Extract(HomogeneousBSplineCurve curve)
        {
            var cut = curve.Extract(interval);
            return reversed ? cut.Reverse() : cut;
        }

        static double[] ReadKnots(HomogeneousBSplineCurve curve)
        {
            var knots = new double[curve.Knots.Length];
            SplineKnots.MapAffine(curve.Knots, knots, curve.DomainStart, curve.DomainEnd, new(0, 1));
            SplineKnots.ValidateMappedKnots(curve.Knots, knots);
            return knots;
        }

        static UvCurveRecord WriteUv(HomogeneousBSplineCurve curve, bool polynomial)
        {
            var knots = ReadKnots(curve);
            if (polynomial)
            {
                var points = ImmutableArray.CreateBuilder<Coordinate2>(curve.ControlPoints.Length);
                foreach (var h in curve.ControlPoints)
                    points.Add(new(h.Numerator.X / h.Weight, h.Numerator.Y / h.Weight));
                return new SplineCurve2dRecord(curve.Degree, points.MoveToImmutable(), [.. knots]);
            }
            var controls = ImmutableArray.CreateBuilder<HomogeneousCoordinate2>(curve.ControlPoints.Length);
            foreach (var h in curve.ControlPoints)
                controls.Add(new(new(h.Numerator.X, h.Numerator.Y), h.Weight));
            return new HomogeneousSplineCurve2dRecord(curve.Degree, controls.MoveToImmutable(), [.. knots]);
        }
    }

    internal static ICurve3d ReadCurve(CurveRecord curve) => curve switch
    {
        SplineCurveRecord spline => BSplineCurve.FromControlNet(spline.Degree, Read(spline.Controls),
            spline.Knots.AsSpan(), spline.Weights.AsSpan()),
        SegmentRecord segment => ReadSegment(segment),
        CircleRecord circle => new Circle3d(ReadFrame(circle.Center, circle.XAxis, circle.YAxis), circle.Radius),
        EllipseRecord ellipse => new Ellipse3d(ReadFrame(ellipse.Center, ellipse.XAxis, ellipse.YAxis), ellipse.XRadius, ellipse.YRadius),
        PolylineRecord polyline => new Polyline3d(Read(polyline.Points)),
        HomogeneousSplineCurveRecord spline => new HomogeneousBSplineCurve(spline.Degree, Read(spline.Controls), spline.Knots.AsSpan()),
        SurfaceIntersectionCurveRecord trace => ReadIntersection(trace),
        CurveOnSurfaceRecord trace => ReadSurfaceTrace(trace),
        _ => throw new NotSupportedException($"Unsupported curve record {curve.GetType().Name}."),
    };

    private static CurveOnSurface ReadSurfaceTrace(CurveOnSurfaceRecord trace)
    {
        trace.ValidateStructure();
        var domain = trace.SurfaceDomain;
        return new(SurfaceConverter.ReadSpline(trace.Surface), (BSplineCurve)ReadCurve(trace.Parameters),
            new(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd), trace.ContinueEndSpans, trace.UseStoredUv);
    }

    private static SurfaceIntersectionCurve3d ReadIntersection(SurfaceIntersectionCurveRecord trace)
    {
        if (trace.Leader is not (SegmentRecord or PolylineRecord or SplineCurveRecord or HomogeneousSplineCurveRecord))
            throw new ArgumentException("An intersection leader must be a segment, polyline, or spline.", nameof(trace));
        return new(SurfaceConverter.ToKernel(trace.FirstSurface), SurfaceConverter.ToKernel(trace.SecondSurface),
            ReadCurve(trace.Leader), trace.Tolerance);
    }

    private static LineSegment3d ReadSegment(SegmentRecord segment)
    {
        var start = Read(segment.Start);
        var end = Read(segment.End);
        if (!start.IsFinite || !end.IsFinite)
            throw new ArgumentException("Segment coordinates must be finite.", nameof(segment));
        return new(start, end);
    }
}
