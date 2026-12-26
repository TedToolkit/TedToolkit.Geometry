using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Identifies a vertex within a B-rep snapshot.</summary>
/// <param name="Index">The zero-based vertex index.</param>
public readonly record struct BrepVertexId(int Index);

/// <summary>Identifies an edge within a B-rep snapshot.</summary>
/// <param name="Index">The zero-based edge index.</param>
public readonly record struct BrepEdgeId(int Index);

/// <summary>Identifies a loop within a B-rep snapshot.</summary>
/// <param name="Index">The zero-based loop index.</param>
public readonly record struct BrepLoopId(int Index);

/// <summary>Identifies a face within a B-rep snapshot.</summary>
/// <param name="Index">The zero-based face index.</param>
public readonly record struct BrepFaceId(int Index);

/// <summary>Identifies a shell within a B-rep snapshot.</summary>
/// <param name="Index">The zero-based shell index.</param>
public readonly record struct BrepShellId(int Index);

/// <summary>Identifies a region within a B-rep snapshot.</summary>
/// <param name="Index">The zero-based region index.</param>
public readonly record struct BrepRegionId(int Index);

/// <summary>A topological vertex with its model-space point.</summary>
/// <param name="Point">The vertex position.</param>
public readonly record struct BrepVertex(Point3d Point)
{
    /// <summary>Gets the tolerance of the vertex in model units. Exact vertices have a zero tolerance.</summary>
    public double Tolerance { get; internal init; }

    /// <summary>Gets the mass attribute, if present on this vertex.</summary>
    public BrepVertexMassAttribute? MassAttribute { get; internal init; }

    /// <inheritdoc />
    public bool Equals(BrepVertex other) => Point == other.Point;

    /// <inheritdoc />
    public override int GetHashCode() => Point.GetHashCode();
}

/// <summary>A topological edge with a directed interval on a spatial curve.</summary>
/// <param name="Curve">The model-space curve whose parameter is used by the edge and its UV trims.</param>
/// <param name="Interval">The curve parameters from the intrinsic start to the intrinsic end.</param>
/// <param name="StartVertex">The topological vertex at the interval minimum, if present.</param>
/// <param name="EndVertex">The topological vertex at the interval maximum, if present.</param>
public readonly record struct BrepEdge(ICurve3d Curve, ParameterInterval Interval, BrepVertexId? StartVertex, BrepVertexId? EndVertex)
{
    // Preserves insertion order for coincident ray candidates when the stored edge curve uses the opposite direction.
    internal bool RayTraversalIsReversed { get; init; }

    internal BrepHeldEdgeOrder? HeldEdgeOrder { get; init; }

    /// <summary>Gets the tolerance of the edge in model units. Exact edges have a zero tolerance.</summary>
    public double Tolerance { get; internal init; }

    /// <summary>Gets the named line, circle, or ellipse of an edge parameterized by its authored spline.</summary>
    /// <remarks>The edge interval is expressed in <see cref="Curve"/>'s parameter.</remarks>
    public ICurve3d? CurveLabel { get; internal init; }

    /// <summary>Gets the mass attribute, if present on this edge.</summary>
    public BrepEdgeMassAttribute? MassAttribute { get; internal init; }

    private sealed record NativeCarrierBinding(ICurve3d Curve, ParameterInterval Interval, bool BareLine,
        LineSegment3d? Basis);

    private NativeCarrierBinding? NativeCarrier { get; init; }

    // Binds the native kind to the current geometry and active interval.
    private NativeCarrierBinding? CurrentNativeCarrier => NativeCarrier is { } source && CurveLabel is null &&
        ReferenceEquals(source.Curve, Curve) && source.Interval == Interval ? source : null;

    internal bool? IsNativeBareLine => CurrentNativeCarrier?.BareLine;

    internal LineSegment3d? NativeLineBasis => CurrentNativeCarrier?.Basis;

    internal BrepEdge WithNativeCarrier(bool? bareLine, LineSegment3d? basis = null) => this with
    {
        NativeCarrier = bareLine is { } known && CurveLabel is null && HasDistinctCarrierControls(Curve, known)
            ? new NativeCarrierBinding(Curve, Interval, known, known ? basis : null) : null,
    };

    private static bool HasDistinctCarrierControls(ICurve3d curve, bool bareLine) => curve switch
    {
        LineSegment3d line => bareLine && line.Start != line.End,
        BSplineCurve { ControlPoints: [var first, var last] } => first != last,
        HomogeneousBSplineCurve { ControlPoints: [var first, var last] } => first != last,
        _ => false,
    };

    /// <inheritdoc />
    public bool Equals(BrepEdge other) => EqualityComparer<ICurve3d>.Default.Equals(Curve, other.Curve) &&
        Interval == other.Interval && StartVertex == other.StartVertex && EndVertex == other.EndVertex;

    /// <inheritdoc />
    public override int GetHashCode() => HashCode.Combine(Curve, Interval, StartVertex, EndVertex);
}

internal readonly record struct BrepHeldEdgeOrder(int OriginalOrder, BrepFaceId PrimaryFace, bool PrimaryIncreasing);

/// <summary>A directed use of an edge in a face boundary.</summary>
/// <param name="Edge">The shared spatial edge.</param>
/// <param name="IsReversed">Whether the use traverses the edge from end to start.</param>
/// <param name="ParameterCurve">The UV trim in the edge's intrinsic direction. A normalized parameter corresponds to the same position on the spatial edge.</param>
public readonly record struct BrepEdgeUse(BrepEdgeId Edge, bool IsReversed, ICurve3d ParameterCurve)
{
    /// <summary>Gets the typed UV curve when the trim has a planar representation.</summary>
    public ICurve2d? UvCurve => ParameterCurve as ICurve2d;
}

/// <summary>An oriented segment of a face's UV boundary.</summary>
/// <param name="Edge">The model-space edge when the trim has nonzero spatial length.</param>
/// <param name="SingularVertex">The model-space vertex when the entire trim collapses to one point.</param>
/// <param name="IsReversed">Whether the traversal reverses the parameter curve.</param>
/// <param name="ParameterCurve">The curve in UV coordinates.</param>
/// <remarks>A trim from a face loop identifies either an edge or a singular vertex.</remarks>
public readonly record struct BrepTrim(BrepEdgeId? Edge, BrepVertexId? SingularVertex, bool IsReversed, ICurve3d ParameterCurve)
{
    internal BrepUvTrimOwnerNamespace UvOwnerNamespace { get; init; }

    /// <summary>Gets the typed UV curve over the trim's modeled interval when it has a planar representation.</summary>
    public ICurve2d? UvCurve => ParameterCurve as ICurve2d;

    /// <summary>Gets the typed UV support with its full authored domain, when present.</summary>
    public ICurve2d? AuthoredUvCurve => ParameterCurve is BoundedUvCurve bounded ? bounded.Source as ICurve2d : UvCurve;

    internal BrepTrim(BrepEdgeUse use) : this(use.Edge, null, use.IsReversed, use.ParameterCurve) { }
}

internal enum BrepUvTrimOwnerNamespace : byte
{
    Body,
    SweepMergePrimary,
}

/// <summary>A face and the side from which a shell uses it.</summary>
/// <param name="Face">The supporting face.</param>
/// <param name="IsReversed">Whether this use reverses the face normal and the winding of its loops.</param>
public readonly record struct BrepFaceUse(BrepFaceId Face, bool IsReversed);

/// <summary>Identifies one occurrence of an edge on a face, before applying shell-side orientation.</summary>
/// <param name="Face">The face containing the trim.</param>
/// <param name="LoopIndex">The zero-based index of the loop within the face.</param>
/// <param name="TrimIndex">The zero-based index in the loop's natural traversal.</param>
/// <param name="IsUpper">Whether radial traversal enters on the natural normal side. It is true for a reversed trim.</param>
public readonly record struct BrepEdgeUseReference(BrepFaceId Face, int LoopIndex, int TrimIndex, bool IsUpper);

/// <summary>An ordered boundary in the face's positive orientation, or a loop collapsed to one vertex.</summary>
public sealed class BrepLoop
{
    private readonly BrepEdgeUse[] _edges;
    private readonly BrepTrim[]? _trims;

    internal BrepLoop(BrepEdgeUse[] edges) => _edges = edges;

    internal BrepLoop(BrepTrim[] trims) : this(trims, null) { }

    internal BrepLoop(BrepTrim[] trims, BrepVertexId? vertex)
    {
        _trims = trims;
        _edges = trims.Where(trim => trim.Edge.HasValue)
            .Select(trim => new BrepEdgeUse(trim.Edge!.Value, trim.IsReversed, trim.ParameterCurve)).ToArray();
        Vertex = vertex;
    }

    /// <summary>Gets the vertex of a point loop, which has no UV trims.</summary>
    public BrepVertexId? Vertex { get; }

    /// <summary>Gets the directed spatial edge uses of the loop in traversal order.</summary>
    public ReadOnlySpan<BrepEdgeUse> Edges => _edges;

    /// <summary>Gets the number of UV trims, including any spans that collapse to a vertex.</summary>
    public int TrimCount => _trims?.Length ?? _edges.Length;

    internal BrepTrim GetTrim(int index) => _trims is null ? new(_edges[index]) : _trims[index];

    internal BrepLoop Copy() => _trims is null ? new((BrepEdgeUse[])_edges.Clone()) : new((BrepTrim[])_trims.Clone(), Vertex);
}

/// <summary>A surface together with the loops that trim it.</summary>
public sealed class BrepFace
{
    private readonly BrepLoopId[] _loops;
    private readonly BrepSweepSurface3d? _adoptedScrewSweep;

    internal BrepFace(BSplineSurface surface, BrepLoopId[] loops) : this(surface, loops, firstSideIsReversed: false) { }

    internal BrepFace(BSplineSurface surface, BrepLoopId[] loops, bool firstSideIsReversed,
        BrepFaceMassAttribute? massAttribute = null, Bounds2d? modeledDomain = null, IBrepFaceLabel? surfaceLabel = null)
        : this(surface, modeledDomain is { } domain && domain != surface.ActiveSurfaceBounds ? surface.Extract(domain) : surface,
            loops, firstSideIsReversed, massAttribute, modeledDomain, surfaceLabel)
    {
    }

    internal BrepFace(PlanarSurface3d plane, Bounds2d domain, BrepLoopId[] loops, bool firstSideIsReversed = false,
        BrepFaceMassAttribute? massAttribute = null)
        : this(plane.CreatePatch(domain), loops, firstSideIsReversed, massAttribute, domain)
    {
        Plane = plane;
    }

    private BrepFace(BSplineSurface nurbsForm, BSplineSurface surface, BrepLoopId[] loops, bool firstSideIsReversed,
        BrepFaceMassAttribute? massAttribute, Bounds2d? modeledDomain, IBrepFaceLabel? surfaceLabel, PlanarSurface3d? plane = null,
        ProceduralBlendSurface3d? proceduralBlend = null, BrepSweepSurface3d? proceduralSweep = null, double tolerance = 0,
        DraftedFaceSurface? draftedSurface = null, BrepSweepSurface3d? adoptedScrewSweep = null,
        NativeScrewExchange? nativeScrew = null)
    {
        if (nurbsForm.HasInteriorBreaks || surface.HasInteriorBreaks)
            throw new ArgumentException("A B-rep face requires a continuous spline chart. Extract each side of a full interior break first.", nameof(nurbsForm));
        Surface = surface;
        NurbsForm = nurbsForm;
        _loops = loops;
        FirstSideIsReversed = firstSideIsReversed;
        MassAttribute = massAttribute;
        ModeledDomain = modeledDomain;
        SurfaceLabel = surfaceLabel;
        Plane = plane;
        ProceduralBlend = proceduralBlend;
        ProceduralSweep = proceduralSweep;
        DraftedSurface = draftedSurface;
        _adoptedScrewSweep = adoptedScrewSweep;
        NativeScrewProvenance = nativeScrew;
        Tolerance = tolerance;
    }

    /// <summary>Whether the primary face use reverses the natural UV orientation.</summary>
    public bool FirstSideIsReversed { get; }

    /// <summary>Gets the parameterized spline over the modeled rectangle of the face.</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the original spline form or the bounded bilinear form of an affine plane.</summary>
    public BSplineSurface NurbsForm { get; }

    /// <summary>Gets the plane whose own coordinates define this face, when authored as an affine plane.</summary>
    public PlanarSurface3d? Plane { get; }

    /// <summary>Gets the stored modeled rectangle, or null when the face uses the spline's natural domain.</summary>
    public Bounds2d? ModeledDomain { get; }

    /// <summary>Gets the analytic label or exact round definition supplied with the spline form.</summary>
    public IBrepFaceLabel? SurfaceLabel { get; }

    /// <summary>Gets the exact offset definition retained beside the face's certified spline form, when present.</summary>
    public OffsetFaceDefinition? OffsetDefinition => SurfaceLabel as OffsetFaceDefinition;

    /// <summary>Gets the procedural definition certified against the modeled spline surface, when present.</summary>
    public ProceduralBlendSurface3d? ProceduralBlend { get; }

    /// <summary>Gets the retained sweep definition and its certificate in the modeled face chart, when present.</summary>
    public BrepSweepSurface3d? ProceduralSweep { get; }

    /// <summary>Gets the screw wall definition carried by this face, when available for explicit evaluation and exchange.</summary>
    public BrepSweepSurface3d? ScrewSweepDefinition =>
        ProceduralSweep?.ScrewDefinition is not null ? ProceduralSweep : _adoptedScrewSweep;

    /// <summary>Gets the retained draft definition certified on this face's authored spline, when present.</summary>
    public DraftedFaceSurface? DraftedSurface { get; }

    /// <summary>Certifies and returns a labeled ball patch on this face's modeled spline rectangle.</summary>
    /// <param name="patch">The spherical support on success, with its original UV chart.</param>
    /// <returns>True when the face has a ball-patch label and its spline satisfies the sphere certificate.</returns>
    public bool TryGetBallPatch([NotNullWhen(true)] out BallPatchSurface3d? patch)
    {
        patch = null;
        return SurfaceLabel is BallPatchLabel { Radius: > 0 } ball && BallPatchSurface3d.TryCreate(Surface, ball, out patch);
    }

    /// <summary>Gets the outer boundary followed by any holes. In UV, the outer loop runs counterclockwise and holes run clockwise.</summary>
    public ReadOnlySpan<BrepLoopId> Loops => _loops;

    /// <summary>Gets the mass attribute, if present on this face.</summary>
    public BrepFaceMassAttribute? MassAttribute { get; }

    /// <summary>Gets the authored face tolerance in model units. Zero uses the body tolerance for gap validation.</summary>
    public double Tolerance { get; }

    // The immutable exchange payload follows face copies only if they retain this spline and modeled chart.
    internal sealed record NativeScrewExchange(ImmutableArray<byte> Surface, string FormFingerprint);

    internal NativeScrewExchange? NativeScrewProvenance { get; }

    internal BrepFace WithNativeScrewProvenance(NativeScrewExchange provenance) =>
        new(NurbsForm, Surface, _loops, FirstSideIsReversed, MassAttribute, ModeledDomain, SurfaceLabel, Plane,
            ProceduralBlend, ProceduralSweep, Tolerance, DraftedSurface, _adoptedScrewSweep, provenance);

    internal BrepFace WithTolerance(double tolerance) => Tolerance == tolerance ? this :
        new(NurbsForm, Surface, _loops, FirstSideIsReversed, MassAttribute, ModeledDomain, SurfaceLabel, Plane,
            ProceduralBlend, ProceduralSweep, tolerance, DraftedSurface, _adoptedScrewSweep, NativeScrewProvenance);

    internal BrepFace WithMassAttribute(BrepFaceMassAttribute? attribute) =>
        new(NurbsForm, Surface, _loops, FirstSideIsReversed, attribute, ModeledDomain, SurfaceLabel, Plane,
            ProceduralBlend, ProceduralSweep, Tolerance, DraftedSurface, _adoptedScrewSweep, NativeScrewProvenance);

    internal BrepFace WithSurfaceLabel(IBrepFaceLabel? label) =>
        new(NurbsForm, Surface, _loops, FirstSideIsReversed, MassAttribute, ModeledDomain, label, Plane,
            ProceduralBlend, ProceduralSweep, Tolerance, Equals(label, SurfaceLabel) ? DraftedSurface : null, _adoptedScrewSweep);

    internal BrepFace WithLoops(BrepLoopId[] loops, bool? firstSideIsReversed = null) =>
        new(NurbsForm, Surface, loops, firstSideIsReversed ?? FirstSideIsReversed, MassAttribute, ModeledDomain, SurfaceLabel, Plane,
            ProceduralBlend, ProceduralSweep, Tolerance, DraftedSurface, _adoptedScrewSweep, NativeScrewProvenance);

    internal BrepFace WithDraftedSurface(DraftedFaceSurface draft) =>
        WithDraftedSurface(draft.OriginalForm, draft.OriginalSupport, draft.UsesOutwardNormal, draft.Draft);

    internal BrepFace WithDraftedSurface(BSplineSurface sourceForm, ISurface3d sourceSupport, bool outward, SurfaceDraft draft)
    {
        ISurface3d? support = sourceSupport switch
        {
            PlanarSurface3d => Plane,
            CylinderSurface3d or ConeSurface3d => DraftedFaceSurface.ReadRadialSupport(SurfaceLabel),
            _ => null,
        };
        if (ProceduralBlend is not null || ProceduralSweep is not null || support is null)
            throw new ArgumentException("The face requires one draft definition and a matching planar or radial support.", nameof(draft));
        var adopted = DraftedFaceSurface.FromCertifiedData(NurbsForm, support, sourceForm, sourceSupport, outward, draft);
        return new(NurbsForm, Surface, _loops, FirstSideIsReversed, MassAttribute, ModeledDomain, SurfaceLabel, Plane,
            tolerance: Tolerance, draftedSurface: adopted);
    }

    internal BrepFace WithProceduralSweep(BrepSweepSurface3d sweep)
    {
        if (!ReferenceEquals(sweep.NurbsForm, Surface))
            throw new ArgumentException("The sweep certificate applies to a different spline form.", nameof(sweep));
        return new(NurbsForm, Surface, _loops, FirstSideIsReversed, MassAttribute, ModeledDomain, SurfaceLabel,
            proceduralSweep: sweep, tolerance: Tolerance);
    }

    internal BrepFace WithScrewSweepDefinition(BrepSweepSurface3d sweep)
    {
        if (sweep.ScrewDefinition is null || !ReferenceEquals(sweep.NurbsForm, Surface))
            throw new ArgumentException("The screw wall certificate applies to a different spline form.", nameof(sweep));
        // Adoption preserves the original spline for evaluation by CAD operations.
        return new(NurbsForm, Surface, _loops, FirstSideIsReversed, MassAttribute, ModeledDomain, SurfaceLabel, Plane,
            tolerance: Tolerance, adoptedScrewSweep: sweep);
    }

    internal BrepFace WithProceduralBlend(ProceduralBlendDefinition3d definition, double bound, ProceduralBlendParameterMap? map,
        bool sectionContinuation = false) =>
        SetProceduralBlend(ProceduralBlendSurface3d.CreateCertified(definition, Surface, bound, map, sectionContinuation));

    internal BrepFace WithPreparedProceduralBlend(ProceduralBlendSurface3d blend)
    {
        if (!ReferenceEquals(blend.NurbsForm, Surface))
            throw new ArgumentException("The prepared blend applies to a different spline form.", nameof(blend));
        return blend.HasVerifiedSplineForm ? SetProceduralBlend(blend) :
            WithProceduralBlend(blend.Definition, blend.FormDeviationBound, blend.ParameterMap, blend.HasSectionContinuation);
    }

    private BrepFace SetProceduralBlend(ProceduralBlendSurface3d blend) =>
        new(NurbsForm, Surface, _loops, FirstSideIsReversed, MassAttribute, ModeledDomain, SurfaceLabel, Plane, blend,
            tolerance: Tolerance);

    internal BrepFace SwapParameterAxes(bool preservePrimarySide = true)
    {
        var domain = ModeledDomain?.Transpose();
        var plane = Plane?.SwapParameterAxes();
        var form = NurbsForm.SwapUV();
        var support = ReferenceEquals(Surface, NurbsForm) ? form : Surface.SwapUV();
        var label = SurfaceLabel switch
        {
            ExactRoundFaceLabel round => SwapLeaderAxis(round),
            CylinderFaceLabel { RoundDefinition: { } round } cylinder => cylinder with { RoundDefinition = SwapLeaderAxis(round) },
            _ => SurfaceLabel,
        };

        static ExactRoundFaceLabel SwapLeaderAxis(ExactRoundFaceLabel round) => round with
        {
            LeaderMap = round.LeaderMap with { Axis = round.LeaderMap.Axis == SurfaceParameterAxis.U ?
                SurfaceParameterAxis.V : SurfaceParameterAxis.U },
        };
        if (OffsetDefinition is { } offset)
            label = new OffsetFaceDefinition(offset.Basis, offset.Distance, offset.FormDeviationBound,
                offset.ParameterMap with { SwapAxes = !offset.ParameterMap.SwapAxes });
        var blend = ProceduralBlend is { } procedural
            ? new ProceduralBlendSurface3d(procedural.Definition, support, procedural.FormDeviationBound,
                procedural.ParameterMap with { SwapAxes = !procedural.ParameterMap.SwapAxes }, procedural.HasSectionContinuation)
            : null;
        var swapped = new BrepFace(form, support, _loops, FirstSideIsReversed != preservePrimarySide, MassAttribute, domain, label, plane, blend,
            ProceduralSweep?.WithSwappedParameters(support), Tolerance, adoptedScrewSweep: _adoptedScrewSweep?.WithSwappedParameters(support));
        return DraftedSurface is { } draft ? swapped.WithDraftedSurface(draft) : swapped;
    }
}

/// <summary>A connected shell of oriented faces, wire edges, or an isolated vertex.</summary>
public sealed class BrepShell
{
    private readonly BrepFaceUse[] _faces;
    private readonly int _authoredFaceUseCount;
    private readonly BrepEdgeId[] _wireEdges;

    internal BrepShell(BrepRegionId region, BrepFaceUse[] faces, BrepEdgeId[]? wireEdges = null)
        : this(region, faces, wireEdges, null) { }

    internal BrepShell(BrepRegionId region, BrepFaceUse[] faces, BrepEdgeId[]? wireEdges, BrepVertexId? vertex,
        int? authoredFaceUseCount = null)
    {
        Region = region;
        _faces = faces;
        _wireEdges = wireEdges ?? [];
        _authoredFaceUseCount = authoredFaceUseCount ?? faces.Length;
        Vertex = vertex;
    }

    /// <summary>Gets the region bounded by this shell.</summary>
    public BrepRegionId Region { get; }

    /// <summary>Gets the oriented face uses in the shell. Both sides of a sheet face can belong to the same shell.</summary>
    public ReadOnlySpan<BrepFaceUse> Faces => _faces;

    // Record import appends implied open-sheet opposites after the authored uses.
    internal ReadOnlySpan<BrepFaceUse> AuthoredFaces => _faces.AsSpan(0, _authoredFaceUseCount);

    /// <summary>Gets the edges in this shell that have no incident face.</summary>
    public ReadOnlySpan<BrepEdgeId> WireEdges => _wireEdges;

    /// <summary>Gets the isolated vertex when the shell consists of one point.</summary>
    public BrepVertexId? Vertex { get; }
}

/// <summary>A part of space associated with its boundary shells.</summary>
public sealed class BrepRegion
{
    private readonly BrepShellId[] _shells;

    internal BrepRegion(bool isExterior, BrepShellId[] shells, bool isVoid = false)
    {
        IsExterior = isExterior;
        IsVoid = isExterior || isVoid;
        _shells = shells;
    }

    /// <summary>Gets whether this is the unbounded exterior region.</summary>
    public bool IsExterior { get; }

    /// <summary>Gets whether this region represents empty space, including bounded cavities.</summary>
    public bool IsVoid { get; }

    /// <summary>Gets the region's boundary shells.</summary>
    public ReadOnlySpan<BrepShellId> Shells => _shells;
}
