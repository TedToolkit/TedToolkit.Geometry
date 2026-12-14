namespace TedToolkit.Geometry.Tess;

/// <summary>Controls sampling and optional face refinement for a B-rep mesh.</summary>
public sealed class BrepTessellationOptions
{
    private int _maximumInteriorPointsPerFace = 200_000;
    private int _maximumPlanningDegreeOfParallelism = 1;
    private double? _minimumTriangleAngleRadians;
    /// <summary>Creates adaptive edge-sampling options in model coordinates.</summary>
    /// <param name="chordTolerance">The positive finite chord error to check at edge quarter points and on refined facets.</param>
    /// <param name="facetAngleRadians">The optional facet turn in radians, greater than zero and at most π.
    /// This criterion applies where the chord error exceeds one thousandth of <paramref name="chordTolerance"/>.</param>
    /// <param name="maximumEdgeLength">The optional positive finite length limit for a chord along a shared edge
    /// and the side length target for a refined face.</param>
    /// <exception cref="ArgumentOutOfRangeException">A specified limit is outside its supported range.</exception>
    public BrepTessellationOptions(double chordTolerance, double? facetAngleRadians = null, double? maximumEdgeLength = null)
    {
        if (!(double.IsFinite(chordTolerance) && chordTolerance > 0))
            throw new ArgumentOutOfRangeException(nameof(chordTolerance));
        if (facetAngleRadians is double angle && !(angle > 0 && angle <= Math.PI))
            throw new ArgumentOutOfRangeException(nameof(facetAngleRadians));
        if (maximumEdgeLength is double length && !(double.IsFinite(length) && length > 0))
            throw new ArgumentOutOfRangeException(nameof(maximumEdgeLength));
        ChordTolerance = chordTolerance;
        FacetAngleRadians = facetAngleRadians;
        MaximumEdgeLength = maximumEdgeLength;
    }

    /// <summary>Gets the maximum sampled chord error in model units.</summary>
    public double ChordTolerance { get; }

    /// <summary>Gets the optional maximum estimated edge turn or refined facet normal spread in radians.</summary>
    public double? FacetAngleRadians { get; }

    /// <summary>Gets the optional maximum distance between successive edge samples in model units.</summary>
    public double? MaximumEdgeLength { get; }

    /// <summary>Gets an optional function that tightens the requested side length at a model-space point.</summary>
    /// <remarks>A finite positive result limits the side length at the sample. Other results leave the active limit in effect.
    /// This option enables interior refinement. When <see cref="MaximumEdgeLength"/> is absent, the body extent supplies
    /// the baseline target. The function should return the same result for repeated evaluations at a point.</remarks>
    public Func<Point3d, double>? MaximumEdgeLengthAt { get; init; }

    /// <summary>Gets whether to derive additional edge length limits from incident face curvature and body extent.</summary>
    /// <remarks>A shared edge takes the smallest face limit. Planes impose no additional limit, and a wire takes
    /// the body limit. An explicit <see cref="MaximumEdgeLength"/> also applies.</remarks>
    public bool UseFaceSizing { get; init; }

    /// <summary>Gets the maximum degree of parallelism for face sizing, edge sampling, and boundary checks for available faces.</summary>
    /// <remarks>The default is one. A larger value allows concurrent calls to <see cref="MaximumEdgeLengthAt"/>
    /// when preparing or tessellating available geometry. Mesh indices and refusal order follow serial planning.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The limit is less than one.</exception>
    public int MaximumPlanningDegreeOfParallelism
    {
        get => _maximumPlanningDegreeOfParallelism;
        init
        {
            ArgumentOutOfRangeException.ThrowIfLessThan(value, 1);
            _maximumPlanningDegreeOfParallelism = value;
        }
    }

    /// <summary>Gets whether to use structured parameter grids on eligible faces.</summary>
    /// <remarks>Uses rectangular, four-sided Coons, or boundary-clipped grids while retaining shared edge samples.
    /// Unsized planar faces use boundary triangulation. Interior refinement and angle shaping take precedence.</remarks>
    public bool UseStructuredFaceGrids { get; init; }

    /// <summary>Gets whether to mesh authored planar faces using their boundary samples alone.</summary>
    /// <remarks>Disables interior points, structured grids, and triangle shaping for explicit planes.
    /// A shared edge still takes the side length of its noncompact neighbors and honors
    /// <see cref="MaximumEdgeLength"/> and the local size field.</remarks>
    public bool CompactPlanarFaces { get; init; }

    /// <summary>Gets whether to refine curved faces and planar faces with a side length target.</summary>
    /// <remarks>Uses constrained Delaunay triangulation in the face chart and retains the shared boundary samples.
    /// A finite face length target enables equilateral lattice seeding where the chart and point budget allow it.</remarks>
    public bool RefineSurfaceInterior { get; init; }

    /// <summary>Gets whether available-mesh planning may retain an approximate fill after boundary crossing repair fails.</summary>
    /// <remarks>The default is false. This option applies to an isolated, single-loop spline face supported by the available mesh routes.
    /// Recovery may leave crossing boundaries uncovered and bypasses ordinary face refinement, shaping, and their quality diagnostics.
    /// <see cref="RefineSurfaceInterior"/> enables optional interior seeds within the face's point budget. The result reports the original refusal on
    /// <see cref="BrepMesh.LenientFaces"/>.</remarks>
    public bool RecoverCrossingFaces { get; init; }

    /// <summary>Gets whether the mesh includes a separate surface normal for each triangle corner.</summary>
    public bool IncludeCornerNormals { get; init; }

    /// <summary>Gets the optional minimum model-space triangle angle sought by surface shaping.</summary>
    /// <remarks>A value enables face refinement and aims to improve triangles by edge flips and projected circumcenters.
    /// Unreached criteria are reported by <see cref="BrepMesh.FaceShapingLimits"/>.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The value is outside (0, π/6].</exception>
    public double? MinimumTriangleAngleRadians
    {
        get => _minimumTriangleAngleRadians;
        init
        {
            if (value is double angle && !(angle > 0 && angle <= BrepMeshSpecification.MaximumMinimumAngleRadians))
                throw new ArgumentOutOfRangeException(nameof(value));
            _minimumTriangleAngleRadians = value;
        }
    }

    internal bool UsesFaceRefinement => RefineSurfaceInterior || MinimumTriangleAngleRadians.HasValue || MaximumEdgeLengthAt is not null;

    internal bool UseQualityMeshSizing { get; init; }

    /// <summary>Gets the limit on interior points added by seeding and refinement per face. Zero uses the boundary points alone.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The limit is negative.</exception>
    public int MaximumInteriorPointsPerFace
    {
        get => _maximumInteriorPointsPerFace;
        init
        {
            ArgumentOutOfRangeException.ThrowIfNegative(value);
            _maximumInteriorPointsPerFace = value;
        }
    }
}

/// <summary>Identifies the limits that stopped subdivision of a shared edge.</summary>
[Flags]
public enum EdgeSamplingLimitReason
{
    /// <summary>The edge satisfied its sampling criteria.</summary>
    None = 0,
    /// <summary>A span reached the subdivision depth limit.</summary>
    Depth = 1,
    /// <summary>The edge reached the sample count limit.</summary>
    SampleCount = 2,
    /// <summary>Floating-point spacing prevented the requested subdivision in parameters or spatial coordinates.</summary>
    ParameterResolution = 4,
}

/// <summary>Reports a shared edge retained at the available resolution.</summary>
/// <param name="Edge">The spatial edge's zero-based index in the B-rep.</param>
/// <param name="Reason">The subdivision limits encountered on the edge.</param>
/// <param name="MaximumChordError">The largest sampled deviation from the curve on a retained span.</param>
/// <param name="MaximumCriterionRatio">The largest ratio of a sampled value to its active limit. A value above one exceeds a sampling criterion.</param>
public readonly record struct BrepEdgeSamplingLimit(int Edge, EdgeSamplingLimitReason Reason,
    double MaximumChordError, double MaximumCriterionRatio)
{
    /// <summary>Gets the chord tolerance used by the sampler, when supplied.</summary>
    public double? ChordTolerance { get; init; }

    /// <summary>Gets whether the sampled chord deviation fits the reported tolerance, or null when it is unknown.</summary>
    public bool? IsWithinChordTolerance => ChordTolerance is { } tolerance ? MaximumChordError <= tolerance : null;
}

/// <summary>Identifies what limited refinement of the retained face mesh.</summary>
[Flags]
public enum FaceRefinementLimitReason
{
    /// <summary>The face met the sampled refinement criteria.</summary>
    None = 0,
    /// <summary>The face reached its interior point limit.</summary>
    PointBudget = 1,
    /// <summary>The face reached the limit on refinement rounds.</summary>
    RoundLimit = 2,
    /// <summary>The shared boundary samples leave a residual above the sampled criteria.</summary>
    FixedBoundary = 4,
    /// <summary>Chart resolution or surface evaluation prevented an insertion or a probe measurement.</summary>
    ParameterResolution = 8,
    /// <summary>The structured chart's requested grid exceeded the grid point limit.</summary>
    GridThinned = 16,
}

/// <summary>Records structured subdivision line counts before and after fitting the face grid limit.</summary>
/// <param name="RequestedULines">The original number of lines along U, including endpoints.</param>
/// <param name="RequestedVLines">The original number of lines along V, including endpoints.</param>
/// <param name="RetainedULines">The number of U lines kept by the subdivision limit.</param>
/// <param name="RetainedVLines">The number of V lines kept by the subdivision limit.</param>
public readonly record struct BrepFaceGridThinning(int RequestedULines, int RequestedVLines, int RetainedULines, int RetainedVLines);

/// <summary>Reports the sampled error for a face retained at the available resolution.</summary>
/// <param name="Face">The zero-based B-rep face index.</param>
/// <param name="Reason">The limits encountered during refinement.</param>
/// <param name="MaximumChordError">The largest measured deviation at a triangle centroid or side midpoint.</param>
/// <param name="MaximumCriterionRatio">The largest ratio of a measured value to its active criterion.</param>
public readonly record struct BrepFaceRefinementLimit(int Face, FaceRefinementLimitReason Reason,
    double MaximumChordError, double MaximumCriterionRatio)
{
    /// <summary>Gets the chord tolerance used to check the retained triangles, when supplied.</summary>
    public double? ChordTolerance { get; init; }

    /// <summary>Gets the number of triangle probes that could not be measured. A shared side counts for each incident triangle.</summary>
    public int UnmeasuredSampleCount { get; init; }

    /// <summary>Gets whether every probe was measurable and the greatest sampled chord error was within the tolerance.</summary>
    /// <remarks>Null indicates an unspecified tolerance. Length or normal turn can still exceed a separate criterion.</remarks>
    public bool? IsWithinChordTolerance => ChordTolerance is { } tolerance
        ? UnmeasuredSampleCount == 0 && MaximumChordError <= tolerance : null;

    /// <summary>Gets the subdivision line counts when the initial structured grid was thinned.</summary>
    public BrepFaceGridThinning? GridThinning { get; init; }
}

/// <summary>Identifies what limited the model-space shaping of a retained face.</summary>
[Flags]
public enum FaceShapingLimitReason
{
    /// <summary>The face satisfied its shaping criteria.</summary>
    None = 0,
    /// <summary>The face reached its interior point limit.</summary>
    PointBudget = 1,
    /// <summary>An insertion would encroach on a shared boundary span.</summary>
    SharedBoundary = 2,
    /// <summary>Two shared spans meet at a corner sharper than the target.</summary>
    BoundaryCorner = 4,
    /// <summary>A triangle of boundary vertices lies in a region thinner than the chord tolerance.</summary>
    NarrowRegion = 8,
    /// <summary>The triangle is too small or degenerate to have a usable circumcenter.</summary>
    TriangleFloor = 16,
    /// <summary>The proposed circumcenter would lie too close to an existing vertex.</summary>
    Crowded = 32,
    /// <summary>The projected circumcenter could not be placed in the chart.</summary>
    ParameterResolution = 64,
    /// <summary>A pole ring or its adjoining triangles could not meet the requested shaping criteria.</summary>
    PoleRing = 128,
}

/// <summary>Reports the smallest retained angle and the reasons a face stopped shaping.</summary>
/// <param name="Face">The zero-based B-rep face index.</param>
/// <param name="MinimumAngleRadians">The smallest noncollapsed triangle angle in model space.</param>
/// <param name="Reason">The limits encountered during shaping.</param>
public readonly record struct BrepFaceShapingLimit(int Face, double MinimumAngleRadians, FaceShapingLimitReason Reason);
