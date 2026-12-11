// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Transcribed from solidcore/src/geom/assert_array/labels.rs and assert_array.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The category of a SolidCore geometry validation check.</summary>
public enum KernelAssertCategory
{
    /// <summary>An uninitialized value.</summary>
    Unknown,
    /// <summary>An angle is less than a tolerance.</summary>
    Angle,
    /// <summary>Box check.</summary>
    Box,
    /// <summary>Data consistency.</summary>
    Cache,
    /// <summary>Closedness.</summary>
    Closed,
    /// <summary>Coincidence.</summary>
    Coincidence,
    /// <summary>Degeneracy.</summary>
    Degenerate,
    /// <summary>Direction.</summary>
    Direction,
    /// <summary>Distance.</summary>
    Distance,
    /// <summary>Domain.</summary>
    Domain,
    /// <summary>Flags are set correctly.</summary>
    Flag,
    /// <summary>A geometric property.</summary>
    Geometric,
    /// <summary>A topology graph property.</summary>
    Topological,
    /// <summary>A gap is less than a tolerance.</summary>
    Gap,
    /// <summary>Insideness.</summary>
    Inside,
    /// <summary>Number of knots.</summary>
    Knots,
    /// <summary>List membership.</summary>
    List,
    /// <summary>Marks.</summary>
    Mark,
    /// <summary>Min is less than max.</summary>
    Minmax,
    /// <summary>Parameterization issues.</summary>
    Parameterization,
    /// <summary>Pointers.</summary>
    Pointer,
    /// <summary>Points are within tolerance.</summary>
    Points,
    /// <summary>X and y radius agree.</summary>
    Radius,
    /// <summary>Scale.</summary>
    Scale,
    /// <summary>Size.</summary>
    Size,
    /// <summary>Data types are correct.</summary>
    Type,
    /// <summary>Values.</summary>
    Values,
    /// <summary>A vector has length.</summary>
    Vector,
    /// <summary>A vector is unit length.</summary>
    UnitVector,
    /// <summary>Poles.</summary>
    Pole,
    /// <summary>The object must pass a nested test.</summary>
    NestedTest,
    /// <summary>The object must have a nested property.</summary>
    NestedProperty,
}

/// <summary>The category, name and published messages of a geometry validation check.</summary>
public readonly record struct KernelAssertLabel(KernelAssertCategory Category, string Name, string? Message, string? MessageForFile = null);

/// <summary>Looks up the native check labels used by geometry validation reports.</summary>
public static class KernelAssertLabels
{
    /// <summary>Gets a check table. Unknown types and unknown indices of multi-table types return the default table.</summary>
    public static ImmutableArray<KernelAssertLabel> Get(long typeCode, ulong listIndex) => typeCode switch
    {
        12082 => Axis2Placement,
        12084 => listIndex switch
        {
            0 => PolarConversion,
            1 => PolarIsCurrent,
            _ => Default,
        },
        14021 => Circle,
        14022 => Ellipse,
        12070 => Attribute,
        14033 => BSplineCurve,
        14001 => Curve,
        12060 => AObject,
        14010 => Line,
        12150 => Tree,
        12152 => HashTable,
        12153 => ObjsInVoxels,
        12020 => SolutionArray,
        15002 => BSplineSurface,
        15011 => Plane,
        15012 => Cone,
        15014 => Sphere,
        15013 => Cylinder,
        15015 => Torus,
        15020 => SurfOfRevolution,
        12088 => Extent1D,
        12090 => Extent2D,
        12092 => Extent3D,
        12096 => PeriodicExtent1D,
        12098 => PolarBox,
        12102 => PseudoBox,
        12104 => DerivSurfDefinition,
        15100 => SurfaceCache,
        15030 => SurfOfExtrusion,
        15001 => Surface,
        14048 => CrvOnSurf,
        14037 => ProjectedCurve,
        16033 => FilletEdge,
        12094 => FilletBrep,
        16034 => FilletVertex,
        16032 => FilletVertexuse,
        16031 => FilletEdgeuse,
        12316 => Bend,
        12318 => Unbend,
        15400 => OffsetSurface,
        14036 => OffsetCurve,
        16055 => Assembly,
        16056 => AssemblyInstance,
        16050 => SagObject,
        16011 => listIndex switch
        {
            0 => Brep,
            1 => ValidatePointers,
            2 => ValidateTolerances,
            3 => CoincidentTopology,
            4 => SubTopology,
            _ => Default,
        },
        16016 => Edge,
        16002 => Face,
        12312 => CurveClassification,
        12313 => CurveInterval,
        12308 => PointClassification,
        16001 => Topology,
        16010 => OwningTopology,
        16005 => Edgeuse,
        16022 => Faceuse,
        16006 => Vertexuse,
        16021 => Vertex,
        16003 => Loop,
        16004 => Loopuse,
        16012 => Region,
        16013 => Shell,
        18005 => PolyFace,
        18004 => CPolyFace,
        18006 => PolyLoop,
        18008 => PolyVertex,
        18007 => PolyEdge,
        18002 => PolyRegion,
        18003 => PolyShell,
        18001 => PolyBrep,
        12225 => listIndex switch
        {
            0 => TrimmingCheckLoopForMiniHourglass,
            1 => TrimmingCheckTessellation,
            2 => TrimmingCheckFace,
            3 => TrimmingCheckLoop,
            _ => Default,
        },
        14053 => CrvInVolume,
        15218 => SrfInVolume,
        22001 => Volume,
        22004 => BSplineVolume,
        22008 => Transform,
        22006 => BendVolume,
        22011 => TwistVolume,
        22010 => UnbendVolume,
        _ => Default,
    };

    /// <summary>Whether the native check reports a warning without invalidating its object.</summary>
    public static bool IsWarning(long typeCode, ulong listIndex, ulong testIndex) => typeCode == 16011 &&
        (listIndex, testIndex) is (0, 21) or (1, 147);

    /// <summary>Gets the reporting class name, including the native fallback for an unknown type.</summary>
    public static string GetTypeName(long typeCode) => typeCode switch
    {
        12082 => "SmAxis2Placement",
        12084 => "SmPolarConversion",
        14021 => "SmCircle",
        14022 => "SmEllipse",
        12070 => "SmAttribute",
        14033 => "SmBSplineCurve",
        14001 => "SmCurve",
        12060 => "SmAObject",
        14010 => "SmLine",
        12150 => "SmTree",
        12020 => "SmSolutionArray",
        15002 => "SmBSplineSurface",
        15011 => "SmPlane",
        15012 => "SmCone",
        15014 => "SmSphere",
        15013 => "SmCylinder",
        15015 => "SmTorus",
        15020 => "SmSurfOfRevolution",
        12088 => "SmExtent1d",
        12090 => "SmExtent2d",
        12092 => "SmExtent3d",
        12096 => "SmPeriodicExtent1d",
        12098 => "SmPolarBox",
        12102 => "SmPseudoBox",
        12104 => "SmDerivSurfDefinition",
        15100 => "SmSurfaceCache",
        15030 => "SmSurfOfExtrusion",
        15001 => "SmSurface",
        14048 => "SmCrvOnSurf",
        14037 => "SmProjectedCurve",
        14053 => "SmCrvInVolume",
        15218 => "SmSrfInVolume",
        16033 => "SmFilletEdge",
        12094 => "SmFilletBrep",
        16034 => "SmFilletVertex",
        16032 => "SmFilletVertexuse",
        16031 => "SmFilletEdgeuse",
        12316 => "SmSpaceBend",
        12318 => "SmSpaceUnbend",
        15400 => "SmOffsetSurface",
        14036 => "SmOffsetCurve",
        16055 => "SmAssembly",
        16056 => "SmAssemblyInstance",
        16050 => "SmSAGObject",
        16011 => "SmBrep",
        22001 => "SmVolume",
        22006 => "SmBendVolume",
        22010 => "SmUnbendVolume",
        22008 => "SmTransform",
        22004 => "SmBSplineVolume",
        22011 => "SmTwistVolume",
        16016 => "SmEdge",
        16002 => "SmFace",
        12312 => "SmCurveClassification",
        12313 => "SmCurveInterval",
        12308 => "SmPointClassification",
        16001 => "SmTopology",
        16010 => "SmOwningTopology",
        16005 => "SmEdgeuse",
        16022 => "SmFaceuse",
        16006 => "SmVertexuse",
        16021 => "SmVertex",
        16003 => "SmLoop",
        16004 => "SmLoopuse",
        16012 => "SmRegion",
        16013 => "SmShell",
        18005 => "SmPolyFace",
        18004 => "SmCPolyFace",
        18006 => "SmPolyLoop",
        18008 => "SmPolyVertex",
        18007 => "SmPolyEdge",
        18002 => "SmPolyRegion",
        18003 => "SmPolyShell",
        18001 => "SmPolyBrep",
        12225 => "SmTrimmingTools",
        _ => "SmDefault",
    };

    private static readonly ImmutableArray<KernelAssertLabel> Default =
    [
        new(KernelAssertCategory.Unknown, "Unknown_Assert", "Accessed an Unknown AssertReport_list - error"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Axis2Placement =
    [
        new(KernelAssertCategory.Angle, "Ortho Vectors", "m_vXAxis and m_vYAxis are orthogonal"),
        new(KernelAssertCategory.UnitVector, "Unit X Vector", "m_vXAxis is a unit vector"),
        new(KernelAssertCategory.UnitVector, "Unit Y Vector", "m_vYAxis is a unit vector"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PolarConversion =
    [
        new(KernelAssertCategory.Flag, "Flags", "m_bPolarConversionPossible must be false when m_cpCurve is NULL"),
        new(KernelAssertCategory.Cache, "Nested Call", "SmPolarConversion::IsCurrent() failed"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PolarIsCurrent =
    [
        new(KernelAssertCategory.Knots, "Knots", "Number of sNaturalKnots != number of m_vNaturalKnots"),
        new(KernelAssertCategory.Knots, "Angles", "sNaturalKnot values != m_vNaturalKnot values"),
        new(KernelAssertCategory.Angle, "Angles", "Computed Angles must match Anlges in storage"),
        new(KernelAssertCategory.Angle, "Angles", "Stored Angles must increase or decrease monotonically"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Circle =
    [
        new(KernelAssertCategory.Radius, "Radius", "m_dRadiusAtXAxis and m_dRadiusAtYAxis are equal"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Ellipse =
    [
        new(KernelAssertCategory.Flag, "bad m_bInsideOut flag value", "m_bInsideOut can only be TRUE for circles"),
        new(KernelAssertCategory.Points, "bad STEP to Nurb Approx", "Dist(EvalSTEP(STEPT), EvalNurb(Convert(STEPT)) greater than tol"),
        new(KernelAssertCategory.Points, "Bad Nurb to STEP Approx", "Dist(NurbPt, EvalSTEP(STEPInversion(NurbPt)) greater than tol"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Attribute =
    [
        new(KernelAssertCategory.Pointer, "Context", "m_vUsers share the same context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> BSplineCurve =
    [
        new(KernelAssertCategory.Pointer, "Bad Null Ptr", "BSplineCurve m_pNurb ptr is NULL"),
        new(KernelAssertCategory.Knots, "Bad Knot Count", "BSplineCurve Knot Vector Start and End knots do not have degree+1 multiplicity"),
        new(KernelAssertCategory.Knots, "Bad Knot Count", "BSplineCurve Knot Vector Internal knot has multiplicity greater than degree"),
        new(KernelAssertCategory.Geometric, "Warn Coincident CPts", "BSplineCurve's 1st two control points are coincident - not an error by itself, but commonly part of a problem."),
        new(KernelAssertCategory.Geometric, "Warn Coincident CPts", "BSplineCurve's last two control points are coincident - not an error by itself, but copmmonly part of a problem."),
        new(KernelAssertCategory.Geometric, "Bad SpeedPt", "2D BSplineCurve Warning: zero-length derivative at interior multiple knot"),
        new(KernelAssertCategory.Geometric, "Bad SpeedPt", "3D BSplineCurve Warning: zero-length derivative at interior multiple knot"),
        new(KernelAssertCategory.Geometric, "Bad CurveKink", "2D BSplineCurve Warning: Kink at interior knot"),
        new(KernelAssertCategory.Geometric, "Bad CurveKink", "3D BSplineCurve Warning: Kink at interior knot"),
        new(KernelAssertCategory.Geometric, "Bad CurveCusp", "2D BSplineCurve ERROR: Curve kinks back on itself at interior knot"),
        new(KernelAssertCategory.Geometric, "Bad CurveCusp", "3D BSplineCurve ERROR: Curve kinks back on itself at interior knot"),
        new(KernelAssertCategory.Geometric, "Bad SpeedPt", "2D BSplineCurve Warning: Interior 1st Deriv too slow, less than AvgSpeed/10000 (often an almost kink or almost singular point - never good practice)"),
        new(KernelAssertCategory.Geometric, "Bad SpeedPt", "3D BSplineCurve Warning: Interior 1st Deriv too slow, less than AvgSpeed/10000 (often an almost kink or almost singular point - never good practice)"),
        new(KernelAssertCategory.Geometric, "Bad CurveCusp", "2D BSplineCurve Warning: Extremely small radius of curvature (often an almost kink point - sometimes what's desired)"),
        new(KernelAssertCategory.Geometric, "Bad CurveCusp", "3D BSplineCurve Warning: Extremely small radius of curvature (often an almost kink point - sometimes what's desired)"),
        new(KernelAssertCategory.Geometric, "Bad Repeated CPts", "BSplineCurve has Internal Coincident ControlPoints (causes internal point singularity)"),
        new(KernelAssertCategory.Knots, "Bad BSpline Rep", "Number of knots inconsistent with number of ControlPoints and Curve degree"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Curve =
    [
        new(KernelAssertCategory.Type, "Type", "m_pOwner is correct type"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> AObject =
    [
        new(KernelAssertCategory.Type, "Data Type", "m_pAttributes is NULL or not the correct type"),
        new(KernelAssertCategory.Pointer, "Context", "pAttrib shares the same context"),
        new(KernelAssertCategory.Pointer, "Context", "pAttrib shares the same context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Line =
    [
        new(KernelAssertCategory.Points, "End Points", "sSTEPStartPoint closer than sNurbEndPoint"),
        new(KernelAssertCategory.Points, "End Points", "sSTEPEndPoint closer than sNurbStartPoint"),
        new(KernelAssertCategory.Points, "End Points", "sSTEPStartPoint closer than sNurbStartPoint"),
        new(KernelAssertCategory.Points, "End Points", "sSTEPEndPoint closer than sNurbEndPoint"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Tree =
    [
        new(KernelAssertCategory.Box, "Bad TreeNode BBox3d size", "TreeNode BBox3d is zero or negative for NonDegenerate Curve/Surface"),
        new(KernelAssertCategory.Box, "Bad TreeNode BBox3d containment", "TreeNode BBox3d not contained by Parent BBox3d"),
        new(KernelAssertCategory.Box, "Bad TreeNode Child1 BBox3d", "Tree ParentNode BBox3d does not contain pChild1 BBox3d"),
        new(KernelAssertCategory.Box, "Bad TreeNode Child2 BBox3d", "Tree ParentNode BBox3d does not contain pChild2 BBox3d"),
        new(KernelAssertCategory.Domain, "Bad TreeNode UVDomain containment", "TreeNode UVDomain not contained by Parent UVdomain"),
        new(KernelAssertCategory.Domain, "Bad TreeNode Child1 UVDomain", "TreeNode UVDomain does not contain pChild1 UVDomain"),
        new(KernelAssertCategory.Domain, "Bad TreeNode Child2 UVDomain", "TreeNode UVDomain does not contain pChild2 UVDomain"),
        new(KernelAssertCategory.Domain, "Bad TreeNode Bezier UVDomain containment", "TreeNode Bezier UVDomain not contained by Parent Bezier UVdomain"),
        new(KernelAssertCategory.Domain, "Bad TreeNode Child1 Bezier UVDomain", "TreeNode Bezier UVDomain does not contain pChild1 Bezier UVDomain"),
        new(KernelAssertCategory.Box, "Bad TreeNode Child2 Bezier UVDomain", "TreeNode Bezier UVDomain does not contain pChild2 Bezier UVDomain"),
        new(KernelAssertCategory.Box, "Bad TreeNode Pseudo Box Size", "TreeNode PseudoBox3d is zero or negative for NonDegenerate Curve/Surface"),
        new(KernelAssertCategory.Box, "Bad TreeNode Pseudo Box containment", "TreeNode PseudoBox3d Volume is greater than Parent PseudoBox3d Volume"),
        new(KernelAssertCategory.Box, "Bad TreeNode Child1 Pseudo Box", "TreeNode PseudoBox3d Volume is less than pChild1 PseudoBox3d Volume"),
        new(KernelAssertCategory.Box, "Bad TreeNode Child2 Pseudo Box", "TreeNode PseudoBox3d Volume is less than pChild2 PseudoBox3d Volume"),
        new(KernelAssertCategory.Topological, "Bad TreeVertices", "Bad SubdivisionTree Vertex Connectivity Graph"),
        new(KernelAssertCategory.Topological, "Bad Tree LeafNode Start Index", "Tree LeafNode has bad StartIndex Value"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> HashTable =
    [
        new(KernelAssertCategory.Cache, "Bad HashTable BucketItem[ii]->BucketIndex", "HashTable BucketItem BucketIndex points to an unused Bucket - should be in bucket and bucket should be used"),
        new(KernelAssertCategory.Cache, "Bad HashTable Total BucketItem count", "HashTable Total BucketItem Count is less than Removed BucketItem Count - Should be Total = Used + Removed BucketItem counts"),
        new(KernelAssertCategory.Cache, "Bad HashTable Total, Removed, Used BucketItem counts", "HashTable Total, Used, and Removed BucketItem Counts are bad - Should be Total = Used + Removed BucketItem counts"),
        new(KernelAssertCategory.Cache, "Bad HashTable Used BucketItem counts", "HashTable Counted-Used != StoredUsed BucketItem counts - Should be equal"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> ObjsInVoxels =
    [
        new(KernelAssertCategory.Cache, "Bad ObjsInVoxels contained m_sHashTable", "ObjsInVoxels contained m_sHashTable failed its m_sHashTable->AssertValid() call"),
        new(KernelAssertCategory.Cache, "Bad conflicting ObjsInVoxels Voxel and bucket counts", "ObjsInVoxels voxel count not equal to HashTable bucket count - should be equal"),
        new(KernelAssertCategory.Cache, "Bad conflicting ObjsInVoxels PointItems and BucketItems counts", "ObjsInVoxels point items count not == HashTable total BucketItems count - should be less than or equal"),
        new(KernelAssertCategory.Cache, "Bad conflicting BucketItem and PointItem iith elements", "ObjsInVoxels m_sHashTable.BucketItem[ii]->m_sItem != associated m_sHashTable.m_sPointItems[ii] - should be equal"),
        new(KernelAssertCategory.Cache, "Bad ObjsInVoxels m_sPointItems[ii] Bad VoxelIndx", "ObjsInVoxels m_sHashTable->BucketItem[ii]->BucketIndex is not within 1 voxel of the VoxelIndex computed from m_sPointItems[ii]->m_sTgtPoint3d"),
        new(KernelAssertCategory.Cache, "Bad ObjsInVoxels m_sHashTable.m_sBucketItems[ii] Bad VoxelIndx", "ObjsInVoxels m_sHashTable.m_sBuckets[m_sHashTable.m_sBucketItems[ii].BucketIndex] does not contain BucketItem[ii]"),
        new(KernelAssertCategory.Cache, "Bad Conflicting BucketItem back m_sItem and m_sItemId values", "ObjsInVoxels &m_sPointItems[m_sHashTable.m_sBucektItems[ii].m_sItemId] != m_sHashTable.m_sBucketItems[ii].m_sItem - they should be the same."),
        new(KernelAssertCategory.Cache, "Bad ObjsInVoxels m_sHashTable.m_sBucketItems[ii].m_sItemId value", "ObjsInVoxels m_sHashTable.m_sBucketItems[ii].m_sItemId index value is not contained in range:[0, m_sPointItems.GetSize()]"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> SolutionArray =
    [
        new(KernelAssertCategory.Size, "Bad SIZE", "m_pData is NULL and m_lSize is zero - should be greater than zero"),
        new(KernelAssertCategory.Size, "Bad SIZE", "m_pData is NULL and m_lMaxSize is zero - should be greater than zero"),
        new(KernelAssertCategory.Size, "Bad SIZE", "m_pData is NotNULL and m_lSize greater than m_lMaxSize - should be less than or equal"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> BSplineSurface =
    [
        new(KernelAssertCategory.Pointer, "Bad NULL Ptr", "SmBSplineSurface m_pNurb ptr is NULL"),
        new(KernelAssertCategory.Parameterization, "Bad Knot Multiplicity", "SmBSplineSurface Knot multiplicity greater than surface degree"),
        new(KernelAssertCategory.Degenerate, "Bad Internal Pole", "SmBSplineSurface has an Internal pole caused by combinations of coincident CPts"),
        new(KernelAssertCategory.Degenerate, "Bad Degnerate CPt Row", "SmBSplineSurface has an internal row or column of all coincident control points"),
        new(KernelAssertCategory.Degenerate, "Warn: Repeated End Cpts", "SmBSplineSurface has a repeated end CPt row. Causes bdry cross-tangents to degenerate to zero - warning"),
        new(KernelAssertCategory.Geometric, "Bad NonMonotonic CPts", "SmBSplineSurface Control Net doubles back on itself probably making a self intersecting surface"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Plane =
    [
        new(KernelAssertCategory.Parameterization, "Domain X", "m_vAnalUVDomain should have length in X"),
        new(KernelAssertCategory.Parameterization, "Domain Y", "m_vAnalUVDomain should have length in Y"),
        new(KernelAssertCategory.Parameterization, "Equal Domain", "sNaturalUVDomain should be equal to m_vAnalUVDomain"),
        new(KernelAssertCategory.Scale, "Scale", "m_vUVScale should be positive in X"),
        new(KernelAssertCategory.Scale, "Scale", "m_vUVScale should be positive in Y"),
        new(KernelAssertCategory.Geometric, "Equal Shapes", "Analytic and Nurb shapes should be equal"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Cone =
    [
        new(KernelAssertCategory.Radius, "Bad Cone Radius", "TopRadius or BotRadius is negative. Both must be >= 0.0 to ensure the apex is not within the domain)"),
        new(KernelAssertCategory.Parameterization, "Bad Cone Parameterization", "GenCurve not the same as the Surface Parameterization in GenCurve direction"),
        new(KernelAssertCategory.Parameterization, "Bad Cone Parameterization", "make sure cone is parameterized in height of cone axis "),
        new(KernelAssertCategory.Angle, "Bad Cone Sweep Direction", "Nurb sweep direction is not CCW about STEP Z axis "),
        new(KernelAssertCategory.Type, "Bad Cone GenCurve type", "GenCurve is not a SmLine type object. It must be. "),
        new(KernelAssertCategory.Distance, "Bad Cone GenCurve LineScale", "GenCurve Line Scale != 1/Cos(m_dSemiAngleRad). It must, to parameterize GenCurve to the cone's height."),
        new(KernelAssertCategory.Geometric, "Bad Cone Pole", "Cone apex (where radius == 0.0) is within the Cone's AnalIvlV placing a pole on the surface interior."),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Sphere =
    [
        new(KernelAssertCategory.Radius, "Positive Radius", "m_dRadius is positive"),
        new(KernelAssertCategory.Parameterization, "Parameterization", "GenCurve has same parameterization as surface"),
        new(KernelAssertCategory.Geometric, "Overlapping Domain", "Analytic U Direction Domain too large (more than 360 deg): spheres can't overlap themselves"),
        new(KernelAssertCategory.Geometric, "Overlapping Domain", "Analytic V Direction Domain too large (more than 180 deg): spheres can't run through poles"),
        new(KernelAssertCategory.Geometric, "Included Singularity", "Analytic V Direction Domain places v=-90 pole within domain interior"),
        new(KernelAssertCategory.Geometric, "Included Singularity", "Analytic V Direction Domain places v=+90 pole within domain interior"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Cylinder =
    [
        new(KernelAssertCategory.Radius, "Zero SemiAngle", "Cones must have zero SemiAngles"),
        new(KernelAssertCategory.Geometric, "Overlapping Domain", "Analytic U Direction Domain too large: cylinders can't overlap themselves"),
        new(KernelAssertCategory.Geometric, "Domain Max", "Analytic U Direction Max Domain larger than +360"),
        new(KernelAssertCategory.Geometric, "Domain Min", "Analytic U Direction Min Domain less than -360"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Torus =
    [
        new(KernelAssertCategory.Radius, "Major Radius", "m_dMajorRadius is greater than zero"),
        new(KernelAssertCategory.Radius, "Minor Radius", "m_dMinorRadius is greater than zero"),
        new(KernelAssertCategory.Parameterization, "Same Parameterization", "Curve and Surface have same paramterization"),
        new(KernelAssertCategory.Geometric, "Overlapping Domain", "Analytic U Direction Domain too large: Tori can't overlap themselves"),
        new(KernelAssertCategory.Geometric, "Overlapping Domain", "Analytic V Direction Domain too large: Tori can't overlap themselves"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> CurveBoundedSurface =
    [
        new(KernelAssertCategory.NestedTest, "UNKNOWN", "Contained BasisSurface must pass its AssertValid tests"),
        new(KernelAssertCategory.NestedTest, "UNKNOWN", "Contained 3DBoundaries curve must pass its AssertValid tests"),
        new(KernelAssertCategory.NestedTest, "UNKNOWN", "Contained UVBoundaries curve must pass its AssertValid tests"),
        new(KernelAssertCategory.Pointer, "Base Surface Context", "Basis surface context must be this surface context"),
        new(KernelAssertCategory.Pointer, "3D Curves Context", "3D Curves context must be this surface context"),
        new(KernelAssertCategory.Pointer, "UV Curves Context", "UV Curves context must be this surface context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> TorusWithSpindleApex =
    [
        new(KernelAssertCategory.Radius, "Major Radius", "m_dMajorRadius is greater than zero"),
        new(KernelAssertCategory.Radius, "Minor Radius", "m_dMinorRadius is greater than zero"),
        new(KernelAssertCategory.Parameterization, "Same Parameterization", "Curve and Surface have same paramterization"),
        new(KernelAssertCategory.Geometric, "Overlapping Domain", "Analytic U Direction Domain too large: Tori can't overlap themselves"),
        new(KernelAssertCategory.Geometric, "Overlapping Domain", "Analytic V Direction Domain too large: Tori can't overlap themselves"),
        new(KernelAssertCategory.Geometric, "Self Intersection", "Spindle torus: Analytic V Direction Domain runs through an apex on the axis"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> SurfOfRevolution =
    [
        new(KernelAssertCategory.Pointer, "Context", "Bad m_pGenCurve does not share same context"),
        new(KernelAssertCategory.Pointer, "Context", "Bad m_vPolarConverter does not share same context"),
        new(KernelAssertCategory.Parameterization, "Parameterization", "Bad GenCurve Anal and NURB intervals don't match appropriate Surface Domain Intervals"),
        new(KernelAssertCategory.Geometric, "Midpoint", "Bad Analytic and NURB GenCurve midPoint values are not the same"),
        new(KernelAssertCategory.Size, "Size", "Bad PolarConverter lAngCount is not greater than one"),
        new(KernelAssertCategory.Angle, "Start Angle", "Bad PolarConverter First polar angle does not equal start SweepInterval bounds"),
        new(KernelAssertCategory.Angle, "End Angle", "Bad PolarConverter Last polar angle does not equal end SweepInterval bounds"),
        new(KernelAssertCategory.Parameterization, "Parameterization", "Bad PolarCurve Anal and NURB intervals does not match appropriate Surface Domain Intervals"),
        new(KernelAssertCategory.Geometric, "Sweep midpoint", "Bad Analytic and NURB Evaluate Sweep near midpoint values not the same"),
        new(KernelAssertCategory.Distance, "Dist V", "Bad GenCurve eval does not map to Surface eval within dScaledZero"),
        new(KernelAssertCategory.Distance, "Dist U", "Bad GenCurve eval does not map to Surface eval within dScaledZero"),
        new(KernelAssertCategory.Domain, "InsideOut GenCurve", "Bad GenCurve and Surface bInsideOut bit values don't match"),
        new(KernelAssertCategory.Domain, "InsideOut PolarCurve", "Bad PolarCurve bInsideOut bit values is not FALSE"),
        new(KernelAssertCategory.Geometric, "Overlapping Domain", "Bad Analytic U Direction Domain too large: SurfOfRevolution can't overlap themselves"),
        new(KernelAssertCategory.Pointer, "Bad GenCurve Owner", "Bad GenCurve owner is not this SmSurfOfRevolution object"),
        new(KernelAssertCategory.Size, "Size", "Bad GenCurve length degenerates SurfOfRevolution to an approximate circular curve"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Extent1D =
    [
        new(KernelAssertCategory.Minmax, "Min Max", "m_dMin <= m_dMax"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Extent2D =
    [
        new(KernelAssertCategory.Minmax, "Min Max", "m_vMin <= m_vMax"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Extent3D =
    [
        new(KernelAssertCategory.Minmax, "Min Max", "m_vMin <= m_vMax"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PeriodicExtent1D =
    [
        new(KernelAssertCategory.Values, "Bad Period", "m_dPeriod must be greater 0.0 and it's not"),
        new(KernelAssertCategory.Values, "Bad Min Boundary", "m_dMin must be in range:[0 m_dPeriod] and it's not"),
        new(KernelAssertCategory.Values, "Bad Max Boundary", "m_dMax must be in range:[0 m_dPeriod] and it's not"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PolarBox =
    [
        new(KernelAssertCategory.Box, "Transform", "Transform is ok"),
        new(KernelAssertCategory.Box, "Box State", "m_ePolarBoxState initialized"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PseudoBox =
    [
        new(KernelAssertCategory.Minmax, "Min Max", "m_aIntervals Min <= Max"),
        new(KernelAssertCategory.UnitVector, "UnitVector", "m_aBasis vectors must be unit length"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> DerivSurfDefinition =
    [
        new(KernelAssertCategory.Size, "Sample Points", "m_lNumSamples is greater than zero"),
        new(KernelAssertCategory.Angle, "Sweep", "End values are between -360 and 360"),
        new(KernelAssertCategory.Pointer, "NULL", "m_pTangentReference is nonNull when m_eTangencyType == SM_TT_G1_FROM_CURVE or SM_TT_DIR_TO_REFERENCE_CURVE"),
        new(KernelAssertCategory.Size, "Cross-Tangent", "m_dStartTanLength and m_dEndTanScale are zero or positive"),
        new(KernelAssertCategory.Angle, "Rotation", "m_dStartAngleDeg and m_dEndAngleDeg are between -360 and 360"),
        new(KernelAssertCategory.Vector, "Vector", "m_vVector is initialized"),
        new(KernelAssertCategory.Type, "Curvature Type", "Requested CurvatureType matches BaseCurve or SurfaceBoundaryCurve construction choice"),
        new(KernelAssertCategory.Size, "Radius of Curvature", "m_dStartRadius and m_dEndRadScale are zero or positive"),
        new(KernelAssertCategory.Pointer, "NULL", "m_pCurvatureReference is non-NULL when m_eCurvatureType == SM_CT_G2_FROM_CURVE"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> SurfaceCache =
    [
        new(KernelAssertCategory.Size, "Bad InsideTreeNode", "INSIDE classified SurfaceCacheNode has NonEmpty Vertex or Curve list. Should be empty."),
        new(KernelAssertCategory.Size, "Bad OutsideTreeNode", "OUTSIDE classified SurfaceCacheNode has NonEmpty Vertex or Curve list. Should be empty."),
        new(KernelAssertCategory.Size, "Bad BoundaryTreeNode", "BOUNDARY classified SurfaceCacheNode has empty Vertex or Curve list. Should be NonEmpty."),
        new(KernelAssertCategory.Flag, "Bad TreeNode", "Node remains unclassified (in/on/out) after FaceContainment is Done"),
        new(KernelAssertCategory.Size, "Bad Assoc Arrays sizes", "m_pUContinuities list size not equal to Surface Unique u Knot list size"),
        new(KernelAssertCategory.Size, "Bad Assoc Arrays sizes", "m_pVContinuities list size not equal to Surface Unique u Knot list size"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> SurfOfExtrusion =
    [
        new(KernelAssertCategory.Vector, "Vector", "m_vExtrusionVec must be initialized"),
        new(KernelAssertCategory.Vector, "Vector Length", "m_vExtrusionVec must be non-zero"),
        new(KernelAssertCategory.Domain, "Analytic X", "m_vAnalUVDomain XLength must be non-zero"),
        new(KernelAssertCategory.Domain, "Analytic Y", "m_vAnalUVDomain YLength must be non-zero"),
        new(KernelAssertCategory.Domain, "Domain Range", "Analytic and Nurb domains must share same range"),
        new(KernelAssertCategory.Distance, "Distance between", "STEP domain point converted to Nurb and back to STEP domain must be the same domain point"),
        new(KernelAssertCategory.Distance, "Distance between", "equivalent STEP and Nurb domain point evaluations must yield same image point values"),
        new(KernelAssertCategory.Domain, "Analytic Interval", "m_vAnalUVDomain->UInterval must be the same as the m_pGenCurve->STEPInterval"),
        new(KernelAssertCategory.Geometric, "Origin", "m_vOrigin is a point on m_pGenCurve"),
        new(KernelAssertCategory.Distance, "Planar", "m_vCurvePoint is on plane"),
        new(KernelAssertCategory.Angle, "Planar", "m_vCurveVec is plane normal"),
        new(KernelAssertCategory.Distance, "Linear", "m_vCurvePoint is on line"),
        new(KernelAssertCategory.Angle, "Linear", "m_vCurveVec is tangent"),
        new(KernelAssertCategory.Geometric, "Linear", "bLinear && bPlanar"),
        new(KernelAssertCategory.Geometric, "Linear", "Unique sweep"),
        new(KernelAssertCategory.Geometric, "Perpendicular", "!bLinear && bPlanar"),
        new(KernelAssertCategory.Geometric, "Perpendicular", "Orthogonal sweep"),
        new(KernelAssertCategory.Geometric, "Independent", "!bLinear && bPlanar"),
        new(KernelAssertCategory.Geometric, "Independent", "NonPlanar sweep"),
        new(KernelAssertCategory.Geometric, "Coplanar", "!bLinear && bPlanar"),
        new(KernelAssertCategory.Geometric, "Coplanar", "Is coplanar"),
        new(KernelAssertCategory.Geometric, "Coplanar", "GenCurve points of tangency with the extrusion direction"),
        new(KernelAssertCategory.Geometric, "NOT_Planar", "!bLinear && !bPlanar"),
        new(KernelAssertCategory.Geometric, "NOT_Planar", "GenCurve points of tangency with the extrusion direction"),
        new(KernelAssertCategory.Domain, "InsideOut GenCurve", "GenCurve bInsideOut bit value should be FALSE"),
        new(KernelAssertCategory.Domain, "GenCurveDomain", "GenCurve Anal and NURB intervals must match appropriate Surface Domain Intervals"),
        new(KernelAssertCategory.Pointer, "Bad GenCurve Owner", "GenCurve owner must be this SmSurfOfExtrusion object"),
        new(KernelAssertCategory.Pointer, "Bad GenCurve Context", "GenCurve context must be this SmSurfOfExtrusion context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Surface =
    [
        new(KernelAssertCategory.Type, "Bad Surf Owner", "Surface->Owner not oneof: NULL, Face, or Geometry with a GenSurface"),
        new(KernelAssertCategory.Geometric, "Bad Surf FlatCorner", "Surface Su and Sv Tangents in at least one corner are parallel"),
        new(KernelAssertCategory.Geometric, "Bad Surf Degenerated to Point", "Surface has degenerated into a single point"),
        new(KernelAssertCategory.Geometric, "Bad Surf Degenerates to Curve", "Surface has degenerated into a single curve"),
        new(KernelAssertCategory.Geometric, "Bad Surf Discontinuity", "Surface sampled IsoLine contains a G1 or C0 discontinuity across a Knot Value"),
        new(KernelAssertCategory.Geometric, "Bad Surf Pole Approximation", "Surface is close to singular at boundary - should be tightened to exactly singular"),
        new(KernelAssertCategory.Coincidence, "Bad Surf Coincidence at Seam", "Open surface has partially coincident boundaries"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> CrvOnSurf =
    [
        new(KernelAssertCategory.NestedTest, "Base Curve", "Base Curve must pass AssertValid"),
        new(KernelAssertCategory.NestedTest, "Compounding Surface", "Compounding Surface must pass AssertValid"),
        new(KernelAssertCategory.Geometric, "Contained Base Curve", "Base Curve must map to domain of the surface"),
        new(KernelAssertCategory.Pointer, "Bad UVCurve Owner", "When owned by CrvOnSurf, ContainedUVCurve->owner must be this SmCrvOnSurf object"),
        new(KernelAssertCategory.Pointer, "Bad Surface Owner", "When owned by CrvOnSurf, ContainedSurface->owner must be this SmCrvOnSurf object"),
        new(KernelAssertCategory.Pointer, "Bad UVCurve Context", "When owned by CrvOnSurf, ContainedUVCurve->context must be this SmCrvOnSurf->context"),
        new(KernelAssertCategory.Pointer, "Bad Surface Context", "When owned by CrvOnSurf, ContainedSurface->context must be this SmCrvOnSurf->context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> ProjectedCurve =
    [
        new(KernelAssertCategory.Values, "Uninitialized Object", "Projection Type is uninitialized to unknown"),
        new(KernelAssertCategory.NestedTest, "Base Curve", "Base Curve must pass AssertValid"),
        new(KernelAssertCategory.Vector, "uninit vector", "vectors defining projection must be initialized"),
        new(KernelAssertCategory.Vector, "zero vector", "vectors defining projection must be nonZero"),
        new(KernelAssertCategory.Vector, "unit vector", "vectors must be unit-length"),
        new(KernelAssertCategory.Pointer, "Base Curve Context", "Base Curve context must be this->m_pContext"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> FilletEdge =
    [
        new(KernelAssertCategory.Unknown, "Unknown", "Not yet implemented"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> FilletBrep =
    [
        new(KernelAssertCategory.Unknown, "UNKNOWN", "Not yet implemented"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> FilletVertex =
    [
        new(KernelAssertCategory.Pointer, "Context", "m_pMate[0] shares the same context"),
        new(KernelAssertCategory.Pointer, "Context", "m_pMate[1] shares the same context"),
        new(KernelAssertCategory.Pointer, "Context", "m_cpCorner shares the same context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> FilletVertexuse =
    [
        new(KernelAssertCategory.Unknown, "UNKNOWN", "Not yet implemented"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> FilletEdgeuse =
    [
        new(KernelAssertCategory.Unknown, "UNKNOWN", "Not yet implemented"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Bend =
    [
        new(KernelAssertCategory.Pointer, "NULL Pointer", "Target Brep must be nonNull"),
        new(KernelAssertCategory.Values, "BendAngle Range", "BendAngle must be in the range -180 to + 180 degrees"),
        new(KernelAssertCategory.Values, "Neg BendRadius", "The rule: NeutralRadius >= KFactor * SheetThickness must be TRUE"),
        new(KernelAssertCategory.UnitVector, "Unit Vector", "BendAxis vector must be unit length"),
        new(KernelAssertCategory.UnitVector, "Unit Vector", "BendDirection vector must be unit length"),
        new(KernelAssertCategory.Vector, "Parallel Vectors", "BendAxis and BendDirection can't be parallel"),
        new(KernelAssertCategory.Values, "KFactor Range", "KFactor must be in the range 0.0 to 1.0"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Unbend =
    [
        new(KernelAssertCategory.Pointer, "NULL Pointer", "Target Brep must be nonNull"),
        new(KernelAssertCategory.Values, "UnbendAngle Range", "UnbendAngle must be in the range -180 to + 180 degrees"),
        new(KernelAssertCategory.Values, "Neg UnbendRadius", "The rule: NeutralRadius >= KFactor * SheetThickness must be TRUE"),
        new(KernelAssertCategory.UnitVector, "Unit Vector", "UnbendAxis vector must be unit length"),
        new(KernelAssertCategory.UnitVector, "Unit Vector", "UnbendDirection vector must be unit length"),
        new(KernelAssertCategory.Vector, "Parallel Vectors", "UnbendAxis and UnbendDirection can't be parallel"),
        new(KernelAssertCategory.Values, "KFactor Range", "KFactor must be in the range 0.0 to 1.0"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> OffsetSurface =
    [
        new(KernelAssertCategory.Pointer, "Context", "m_pSurface shares the same context"),
        new(KernelAssertCategory.Pointer, "Bad Surface Owner", "Base Surface owner must be this SmOffsetSurface object"),
        new(KernelAssertCategory.Degenerate, "Intersecting Surface", "Offset Surface has self-intersecting interior"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> OffsetCurve =
    [
        new(KernelAssertCategory.Pointer, "Context", "m_pSurface shares the same context"),
        new(KernelAssertCategory.Pointer, "Bad Curve Owner", "Base Curve owner must be this SmOffsetCurve object"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Assembly =
    [
        new(KernelAssertCategory.Pointer, "Context", "m_vInstances share the same context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> AssemblyInstance =
    [
        new(KernelAssertCategory.Pointer, "Context", "m_pAssembly shares the same context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> SagObject =
    [
        new(KernelAssertCategory.Unknown, "UNKNOWN", "Not Implemented Yet"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Brep =
    [
        new(KernelAssertCategory.Pointer, "Bad Context", "m_pInfiniteRegion Context not the same as Brep Context"),
        new(KernelAssertCategory.Pointer, "Bad Context", "m_pFaceListHead Context not the same as Brep Context"),
        new(KernelAssertCategory.Pointer, "Bad Context", "m_pEdgeListHead Context not the same as Brep Context"),
        new(KernelAssertCategory.Pointer, "Bad Context", "m_pCFaceListHead Context not the same as Brep Contextt"),
        new(KernelAssertCategory.Pointer, "Bad Context", "m_pCEdgeListHead Context not the same as Brep Context"),
        new(KernelAssertCategory.Pointer, "Bad Context", "m_pVertexListHead Context not the same as Brep Context"),
        new(KernelAssertCategory.Pointer, "Bad Context", "m_pDeletedSurfaces Context not the same as Brep Context"),
        new(KernelAssertCategory.Size, "Bad Face Count", "MultiRegion Breps must have some faces"),
        new(KernelAssertCategory.Inside, "Bad Infinite Region", "m_pInfiniteRegion is incorrect"),
        new(KernelAssertCategory.Pointer, "Bad Infinite Region", "m_pInfiniteRegion must be first in the region list"),
        new(KernelAssertCategory.Type, "Bad Outer Shell Type", "OuterShell not a faceuse shell, must be"),
        new(KernelAssertCategory.Closed, "Bad Outer Shell closed", "OuterShell not closed, must be "),
        new(KernelAssertCategory.Inside, "Bad Inner shells", "NonInfiniteRegion Inner shell is not geometrically inside its containing outerShell"),
        new(KernelAssertCategory.Pointer, "Bad Context", "Brep Shell Context not equal to Brep Context"),
        new(KernelAssertCategory.Pointer, "Bad Context", "Brep Face Context not equal to Brep Context"),
        new(KernelAssertCategory.Coincidence, "Bad Coincidence", "Brep contains Coincident Geometry"),
        new(KernelAssertCategory.Size, "Bad Region/Shell Counts", "multiRegion Brep has an empty region with no shells, must have at least 1"),
        new(KernelAssertCategory.Size, "Bad InfiniteRegion/Shell Counts", "multiRegion Brep Infinite region has no closed inner shell, must have at least 1"),
        new(KernelAssertCategory.Size, "Region Count", "Brep region count not equal a topology traversal region count, must be"),
        new(KernelAssertCategory.Pointer, "Region Connectivity", "Regions found by topology traversal should be the same as the Brep's region list"),
        new(KernelAssertCategory.NestedTest, "Bad SubTopology", "A Brep SubTopology Region, Shell, Face, Loop, Edge, or Vertex object failed its AssertValid checks"),
        new(KernelAssertCategory.Topological, "Suspicious Shell Count", "Warning MultiFace Brep has one shell for every face - it's likely this Brep should be sent to Stitch()"),
        new(KernelAssertCategory.Topological, "Bad Shell Count", "Brep with only lamina edges does not have as many shells as faces"),
        new(KernelAssertCategory.Geometric, "Bad Brep Tol", "stored Brep ZoneTol not equal the SmTol::Consistent Tolerance Model value"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> ValidatePointers =
    [
        new(KernelAssertCategory.Values, "Tolerance", "Tolerance less than effective zero"),
        new(KernelAssertCategory.Pointer, "Null", "Wire edge pointer is Null"),
        new(KernelAssertCategory.Pointer, "Null", "Wire edgeuse pointer is Null"),
        new(KernelAssertCategory.Closed, "Closed", "SmTrimmingTools::CheckFace reported some error"),
        new(KernelAssertCategory.Pointer, "Context", "Face and brep share the same context"),
        new(KernelAssertCategory.Values, "Tolerance", "Face tolerance relative to brep tolerance"),
        new(KernelAssertCategory.Values, "Tolerance", "Face tolerance relative to brep tolerance"),
        new(KernelAssertCategory.Pointer, "Surface", "Face has underlying surface"),
        new(KernelAssertCategory.Pointer, "Context", "Surface and brep share the same context"),
        new(KernelAssertCategory.Pointer, "Owner", "Surface has owner"),
        new(KernelAssertCategory.Pointer, "Valid", "Surface passes validity check"),
        new(KernelAssertCategory.Domain, "Domain", "Face conatined within surface domain"),
        new(KernelAssertCategory.Pointer, "Null", "Face has a primary faceuse"),
        new(KernelAssertCategory.Pointer, "Context", "Faceuse and brep share same context"),
        new(KernelAssertCategory.Direction, "Orient", "Faceuse is SM_OT_SAME "),
        new(KernelAssertCategory.Pointer, "Null", "Faceuse mate is non-Null"),
        new(KernelAssertCategory.Pointer, "Context", "Faceuse mate and brep share same context"),
        new(KernelAssertCategory.Direction, "Orient", "Mated faceuses share same orientation"),
        new(KernelAssertCategory.Pointer, "Pointer", "Faceuse backpointer to brep"),
        new(KernelAssertCategory.Pointer, "Pointer", "Faceuse points to face"),
        new(KernelAssertCategory.Pointer, "Pointer", "Faceuse mate points to face"),
        new(KernelAssertCategory.Pointer, "Pointer", "Faceuse mates agree"),
        new(KernelAssertCategory.Pointer, "Pointer", "Faceuse mates agree"),
        new(KernelAssertCategory.Pointer, "Null", "Shell is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Shell is non-Null"),
        new(KernelAssertCategory.Pointer, "Context", "Shell and brep share same context"),
        new(KernelAssertCategory.Pointer, "Context", "Shell and brep share same context"),
        new(KernelAssertCategory.Type, "Type", "Shell is faceuse shell"),
        new(KernelAssertCategory.Type, "Type", "Shell is faceuse shell"),
        new(KernelAssertCategory.Pointer, "Pointer", "Loop points back to face"),
        new(KernelAssertCategory.Pointer, "Null", "Loopuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Loopuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Context", "Loop and brep share same context"),
        new(KernelAssertCategory.Pointer, "Context", "Loopuse and brep share same context"),
        new(KernelAssertCategory.Pointer, "Context", "Loopuse and brep share same context"),
        new(KernelAssertCategory.Direction, "Orient", "Outer loopuse is SM_OT_SAME"),
        new(KernelAssertCategory.Direction, "Orient", "Outer loopuse is SM_OT_SAME"),
        new(KernelAssertCategory.Type, "Type", "Outer loopuse is vertex loopuse"),
        new(KernelAssertCategory.Type, "Type", "Outer loopuse is vertex loopuse"),
        new(KernelAssertCategory.Direction, "Orient", "Inner loopuse is SM_OT_OPPOSITE"),
        new(KernelAssertCategory.Direction, "Orient", "Inner loopuse is SM_OT_OPPOSITE"),
        new(KernelAssertCategory.Pointer, "Pointer", "Loopuse points back to loop"),
        new(KernelAssertCategory.Pointer, "Pointer", "Loopuse points back to loop"),
        new(KernelAssertCategory.Pointer, "Pointer", "Loopuse mate points back to loop"),
        new(KernelAssertCategory.Pointer, "Pointer", "Loopuse mate points back to loop"),
        new(KernelAssertCategory.Pointer, "Null", "Starting edgeuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Context", "Edgeuse and brep share same context"),
        new(KernelAssertCategory.Points, "Point", "Edgeuse and edge share same end point"),
        new(KernelAssertCategory.Type, "Type", "EdgeuseType is a SmLoopuse_type"),
        new(KernelAssertCategory.Pointer, "Pointer", "m_pSorLU points back to Loopuse"),
        new(KernelAssertCategory.Pointer, "Pointer", "Edgeuse CW points back to Edgeuse"),
        new(KernelAssertCategory.Pointer, "Null", "Starting edgeuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Context", "Edgeuse and brep share same context"),
        new(KernelAssertCategory.Points, "Point", "Edgeuse and edge share same end point"),
        new(KernelAssertCategory.Type, "Type", "EdgeuseType is a SmLoopuse_type"),
        new(KernelAssertCategory.Pointer, "Pointer", "m_pSorLU points back to Loopuse"),
        new(KernelAssertCategory.Pointer, "Pointer", "Edgeuse CW points back to Edgeuse"),
        new(KernelAssertCategory.Pointer, "Context", "Edge and brep share same context"),
        new(KernelAssertCategory.Direction, "Orient", "Edge orientations are correct"),
        new(KernelAssertCategory.Values, "Tolerance", "Edge tolerance relative to brep tolerance"),
        new(KernelAssertCategory.Values, "Tolerance", "Edge tolerance relative to brep tolerance"),
        new(KernelAssertCategory.Pointer, "Valid", "Bad Edge fails pE->ValidateGeometry(FALSE) check"),
        new(KernelAssertCategory.Size, "Size", "Edgeuse has even number of mates"),
        new(KernelAssertCategory.Direction, "Orient", "Edgeuse orientation opposite to mate"),
        new(KernelAssertCategory.Pointer, "Pointer", "Edgeuse points back to edge"),
        new(KernelAssertCategory.Type, "Type", "Shell is vertex shell"),
        new(KernelAssertCategory.Pointer, "Null", "Edgeuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Pointer", "Edgeuse points back to edgeuse"),
        new(KernelAssertCategory.Pointer, "Null", "Edgeuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Pointer", "Edgeuse points back to edgeuse"),
        new(KernelAssertCategory.Points, "Point", "Edge endpoints within face domain"),
        new(KernelAssertCategory.Points, "Point", "Edge endpoints within face domain"),
        new(KernelAssertCategory.Points, "Point", "Edge endpoints within face domain"),
        new(KernelAssertCategory.Pointer, "Null", "Vertexuse is non-Null"),
        new(KernelAssertCategory.Type, "Type", "Vertexuse is SmEdgeuse_TYPE) "),
        new(KernelAssertCategory.Pointer, "Pointer", "Vertexuse points back to edgeuse) "),
        new(KernelAssertCategory.Pointer, "Pointer", "Radial partner points back to edgeuse) "),
        new(KernelAssertCategory.Pointer, "Pointer", "Mate partner points back to edgeuse) "),
        new(KernelAssertCategory.Pointer, "Pointer", "Loopuse and mate share loop"),
        new(KernelAssertCategory.Pointer, "Null", "Faceuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Faceuse mate is non-Null"),
        new(KernelAssertCategory.Pointer, "Pointer", "faceuse and mate share same face"),
        new(KernelAssertCategory.Values, "Tolerance", "Vertex tolerance relative to brep tolerance"),
        new(KernelAssertCategory.Values, "Tolerance", "Vertex tolerance relative to brep tolerance"),
        new(KernelAssertCategory.Pointer, "Pointer", "Vertexuse points back to vertex) "),
        new(KernelAssertCategory.Pointer, "Null", "Shell is non-Null"),
        new(KernelAssertCategory.Type, "Type", "Shell type is SmVertexuse_TYPE) ) "),
        new(KernelAssertCategory.Pointer, "Pointer", "Shell points back to vertexuse"),
        new(KernelAssertCategory.Pointer, "Null", "Loopuse is non-Null"),
        new(KernelAssertCategory.Type, "Type", "Loopuse type is SmVertexuse_TYPE) ) "),
        new(KernelAssertCategory.Pointer, "Pointer", "Loopuse points back to vertexuse"),
        new(KernelAssertCategory.Pointer, "Null", "Edgeuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Pointer", "Edgeuse points back to vertexuse"),
        new(KernelAssertCategory.Pointer, "Null", "Edgeuse edge is non-Null"),
        new(KernelAssertCategory.Pointer, "Pointer", "Shell region points back to region"),
        new(KernelAssertCategory.Pointer, "Pointer", "Face shell points back to shell"),
        new(KernelAssertCategory.Size, "Size", "Composite edges has at least two edges"),
        new(KernelAssertCategory.Pointer, "Pointer", "Radial edgeuse is next edgeuse"),
        new(KernelAssertCategory.Pointer, "Pointer", "Edgeuses share same region"),
        new(KernelAssertCategory.Direction, "Orient", "Edgeuse orientation opposite to pair"),
        new(KernelAssertCategory.Direction, "Orient", "Edgeuse orientation same to pair"),
        new(KernelAssertCategory.Direction, "Orient", "Edgeuse orientation the same"),
        new(KernelAssertCategory.Direction, "Orient", "Loopuse orientation the same"),
        new(KernelAssertCategory.Direction, "Orient", "Loopuse orientation opposite"),
        new(KernelAssertCategory.Direction, "Orient", "Loopuse orientation the same"),
        new(KernelAssertCategory.Direction, "Orient", "Loopuse orientation opposite"),
        new(KernelAssertCategory.Pointer, "Pointer", "Primary loopuse on primary faceuse"),
        new(KernelAssertCategory.Pointer, "Pointer", "Faceuse shell contains faceuse"),
        new(KernelAssertCategory.Pointer, "Pointer", "Faceuse shell contains faceuse"),
        new(KernelAssertCategory.Pointer, "Null", "Loopuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Loopuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Pointer", "Primary loopuse edgeuses are mated to the mate loopuse edgeuses"),
        new(KernelAssertCategory.Pointer, "Null", "Brep context is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Brep infinite region is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Brep face list head is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Brep edge list head is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Brep vertex list head is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Region owner is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Shell owner is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Shell owned-use list is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Face owner is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Face surface is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Face primary faceuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Faceuse face is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Faceuse mate is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Faceuse shell owner is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Faceuse first loopuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Loop primary loopuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Loopuse loop is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Loopuse mate is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Loopuse faceuse owner is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Loopuse start edgeuse or vertexuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Edge owner is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Edge curve is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Edge primary edgeuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Edgeuse owning edge is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Edgeuse vertexuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Edgeuse shell or loopuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Loop edgeuse CCW neighbor is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Loop edgeuse CW neighbor is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Edgeuse next radial-list neighbor is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Edgeuse last radial-list neighbor is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Vertex owner is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Vertex first vertexuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Vertexuse owning vertex is non-Null"),
        new(KernelAssertCategory.Pointer, "Null", "Vertexuse shell, loopuse, or edgeuse is non-Null"),
        new(KernelAssertCategory.Pointer, "Pointer", "Loopuse edgeuse CCW walk closed"),
        new(KernelAssertCategory.Geometric, "Warn Reversed End", "Edge curve or UV trim curve end turns back on itself (control polygon reversed at an end)"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> ValidateTolerances =
    [
        new(KernelAssertCategory.Geometric, "Bad Gap", "Edge/Vertex gap across Edgeuse start larger than tol"),
        new(KernelAssertCategory.Geometric, "Bad Gap", "Vertex/Face gap across Edgeuse start larger than tol"),
        new(KernelAssertCategory.Geometric, "Bad Gap", "Edge/Vertex gap across Edgeuse end larger than tol"),
        new(KernelAssertCategory.Geometric, "Bad Gap", "Vertex/Face gap across Edgeuse end larger than tol"),
        new(KernelAssertCategory.Geometric, "Bad Gap", "Edge/Surface gap across Edgeuse larger than tol"),
        new(KernelAssertCategory.Geometric, "Bad Gap", "Edge/UVTrimCurve gap across Edgeuse larger than tol"),
        new(KernelAssertCategory.Geometric, "Bad Gap", "UVTrimCurve/Vertex gap across Edgeuse start larger than tol"),
        new(KernelAssertCategory.Geometric, "Bad Gap", "UVTrimCurve/Vertex gap across Edgeuse end larger than tol"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> CoincidentTopology =
    [
        new(KernelAssertCategory.Geometric, "Bad Coincident Vertex", "Vertex pair is coincident, it's likely this Brep should be sent to Stitch()"),
        new(KernelAssertCategory.Geometric, "Bad Coincident   Edge", "Edge   pair is coincident, it's likely this Brep should be sent to Stitch()"),
        new(KernelAssertCategory.Geometric, "Bad Coincident   Face", "Face   pair is coincident, it's likely this Brep should be sent to Stitch()"),
        new(KernelAssertCategory.Geometric, "Bad Vertex/Edge Connection", "Vertex not connected to nearby Edge, it's likely this Brep should be sent to Stitch()"),
        new(KernelAssertCategory.Geometric, "Bad Vertex/Face Connection", "Vertex not connected to nearby Face, it's likely this Brep should be sent to Stitch()"),
        new(KernelAssertCategory.Geometric, "Bad Edge/Face   Connection", "Edge   not connected to nearby Face, it's likely this Brep should be sent to Stitch()"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> SubTopology =
    [
        new(KernelAssertCategory.Pointer, "Bad Region", "Region failed AssertValid during AssertSubTopology call"),
        new(KernelAssertCategory.Pointer, "Bad Shell", "Shell  failed AssertValid during AssertSubTopology call"),
        new(KernelAssertCategory.Pointer, "Bad Face", "Face   failed AssertValid during AssertSubTopology call"),
        new(KernelAssertCategory.Pointer, "Bad CFace", "CFace  failed AssertValid during AssertSubTopology call"),
        new(KernelAssertCategory.Pointer, "Bad Loop", "Loop   failed AssertValid during AssertSubTopology call"),
        new(KernelAssertCategory.Pointer, "Bad Edge", "Edge   failed AssertValid during AssertSubTopology call"),
        new(KernelAssertCategory.Pointer, "Bad CEdge", "CEdge  failed AssertValid during AssertSubTopology call"),
        new(KernelAssertCategory.Pointer, "Bad Vertex", "Vertex failed AssertValid during AssertSubTopology call"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Edge =
    [
        new(KernelAssertCategory.Pointer, "Bad Curve", "m_pCurve is NULL"),
        new(KernelAssertCategory.Pointer, "Bad Context", "Edge and m_pCurve have different contexts"),
        new(KernelAssertCategory.Domain, "Bad Domain", "Edge m_vInterval not contained in m_pCurve->NaturalInterval"),
        new(KernelAssertCategory.Pointer, "Bad Primary EU", "Edge m_pList (its primary EU) is NULL"),
        new(KernelAssertCategory.NestedTest, "Bad SubTopology", "An Edge SubTopology Vertex failed its AssertValid check"),
        new(KernelAssertCategory.Geometric, "Bad Edge Tol", "Edge Tolerance less than Brep Tol"),
        new(KernelAssertCategory.Geometric, "Bad Edge Tol", "Edge Tolerance greater than 1000 times Brep Tol"),
        new(KernelAssertCategory.Geometric, "Bad Edge Length", "Edge Length less than Edge tolerance"),
        new(KernelAssertCategory.Topological, "Bad Edgeuse TYPE", "Edgeuse of Manifold or Spine Edge is not TYPE SmLoopuse_TYPE"),
        new(KernelAssertCategory.Angle, "Bad Sector Ang Sequence", "An Edge->Edgeuse/RadialEdgeuse pair of radial angles do not increase monotonically"),
        new(KernelAssertCategory.Angle, "Bad Radial AngleDeg", "An Edge->Edgeuse/PrimaryEdgeuse sector AngleDeg not computed from 0.0 to 360.0"),
        new(KernelAssertCategory.Topological, "Bad Vertex Ptrs", "Not all Edge->Edgeuse->Vertexuse->Vertices map to the same two vertices"),
        new(KernelAssertCategory.Geometric, "Bad Edge Tol", "stored Vertex ZoneTol not equal the SmTol::Consistent Tolerance Model value"),
        new(KernelAssertCategory.Geometric, "Bad Edge loc", "Edge not within XSectTol3d of all Face->Surfaces"),
        new(KernelAssertCategory.Direction, "Bad Edgeuse Orientations", "Edgeuses do not follow same-opposite-same-opposite ordering"),
        new(KernelAssertCategory.Pointer, "Edge Vertex Cnt", "Closed edges must have one vertex, open edges 2"),
        new(KernelAssertCategory.Geometric, "Edge/Vertex Gap", "start edge/vertex gap must be less than edge + vertex tolerance"),
        new(KernelAssertCategory.Geometric, "Edge/Vertex Gap", "end edge/vertex gap must be less than edge + vertex tolerance"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Face =
    [
        new(KernelAssertCategory.Pointer, "Context", "Face and its m_pFU must share the same context"),
        new(KernelAssertCategory.Pointer, "Context", "Face and its m_pSurface must share the same context"),
        new(KernelAssertCategory.Domain, "UV Domain", "Face UVDomain must be contained in m_pSurface->NaturalUVDomain"),
        new(KernelAssertCategory.Pointer, "m_pSurface", "Face->Surface pointer must be nonNULL"),
        new(KernelAssertCategory.Pointer, "Face->Surface->Face", "Face->Surface->Face must be this Face"),
        new(KernelAssertCategory.Pointer, "Composite Face", "When Surface->Face is composite, this face must be the SurfaceFace or one its members"),
        new(KernelAssertCategory.Pointer, "Composite Face", "When Surface->Face is not composite, the SurfaceFace must be this face"),
        new(KernelAssertCategory.NestedTest, "CheckFaceFailure", "SmTrimmingTools::CheckFace reported problems"),
        new(KernelAssertCategory.Pointer, "Edge Vertex Cnt", "Closed edges must have one vertex, open edges 2"),
        new(KernelAssertCategory.Geometric, "Edge/Vertex Gap", "start edge/vertex gap must be less than edge + vertex tolerance"),
        new(KernelAssertCategory.Geometric, "Edge/Vertex Gap", "end edge/vertex gap must be less than edge + vertex tolerance"),
        new(KernelAssertCategory.Pointer, "vertexuse/faceuse", "Vertexuse must connect to Faceuse for LoopuseTypes and an EdgeuseTypes not connected to wires"),
        new(KernelAssertCategory.Geometric, "Face->Vertex", "Every Face->Vertex must classify back to the face"),
        new(KernelAssertCategory.Pointer, "Face->Vertex", "Every Face->Vertex must connect back to the face at least once"),
        new(KernelAssertCategory.Pointer, "Face->Loop", "Face->EdgeLoopuse must have at least 1 edgeuse and Face->VertexLoopuses must have no edgesuses"),
        new(KernelAssertCategory.Pointer, "Face->Loop", "Every loop->Loopuse->Edge must by used by both loop->loopuses"),
        new(KernelAssertCategory.Pointer, "Face->Loop", "both loop->loopuses must connect to the same number of loop->edges"),
        new(KernelAssertCategory.Geometric, "Face->ClosedEdge", "Gap between ends of a single edge loop must be less than tol"),
        new(KernelAssertCategory.Pointer, "Face->Loop->Edgeuse lists", "The order of edgeuses in paired face->loopuses must match"),
        new(KernelAssertCategory.Geometric, "Face->Edge/Edge Gap", "EdgeEndPoint/NextEdgeStartPoint Loop Gap must be less than EdgeTol+EdgeTol"),
        new(KernelAssertCategory.Geometric, "Face->Edge/Edge Gap", "StartLoopPoint/EndLoopPoint Loop Gap must be less than EdgeTol+EdgeTol"),
        new(KernelAssertCategory.NestedTest, "Bad SubTopology", "A Face SubTopology Loop, Edge, or Vertex object failed its AssertValid checks"),
        new(KernelAssertCategory.Domain, "UV Domain", "Face UVDomain must be a NonZero area"),
        new(KernelAssertCategory.Domain, "UV Domain", "Face UVDomain must be contained within Surface UVDomain"),
        new(KernelAssertCategory.Pole, "Face missing PoleVertex", "Face Surface Pole in Brep must be marked by a Vertex"),
        new(KernelAssertCategory.Geometric, "Too Small Face Tol", "Face Tolerance less than Brep Tol"),
        new(KernelAssertCategory.Geometric, "Too Large Face Tol", "Face Tolerance greater than 1000 times Brep Tol"),
        new(KernelAssertCategory.Geometric, "Degenerate Face", "Zero Area Face degenerates to a point location"),
        new(KernelAssertCategory.Geometric, "Degenerate Face", "Zero Area Face degenerates to a curve shape"),
        new(KernelAssertCategory.Geometric, "Face crosses Seam", "Face boundary illegally crosses a surface seam."),
        new(KernelAssertCategory.Geometric, "Bad Face Tol", "stored Face ZoneTol not equal the SmTol::Consistent Tolerance Model value"),
        new(KernelAssertCategory.Geometric, "Face missing SeamEdge", "Face Surface Seam in Brep must be marked by an Edge"),
        new(KernelAssertCategory.Coincidence, "Face has Coincident Vertices", "Face has Coincient Vertices."),
        new(KernelAssertCategory.Coincidence, "Face has Coincident Edges", "Face has Coincident Edges."),
        new(KernelAssertCategory.Coincidence, "Face has partially Coincident Edges", "Face has partially Coincident Edges."),
        new(KernelAssertCategory.Pointer, "m_pSurface", "Face->Surface owner is NULL"),
        new(KernelAssertCategory.Geometric, "Face Near missing Seam", "Face Surface Seam has suspicious Edge near seam"),
        new(KernelAssertCategory.Inside, "Bad Loop Nesting", "Face InnerLoop must lie inside the Face OuterLoop and outside every other InnerLoop"),
        new(KernelAssertCategory.Geometric, "Intersecting Face Loops", "Face Loops must be disjoint in the Face UVSpace, sharing no Vertex, Edge or crossing"),
        new(KernelAssertCategory.Topological, "Connected Face Loops", "Face Loops must not share a Vertex"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> CurveClassification =
    [
        new(KernelAssertCategory.Pointer, "Bad m_cpCurve", "m_cpCurve is NULL"),
        new(KernelAssertCategory.Flag, "Bad CurrentCrvFlag Value", "m_bIsCurveCurrent must equal 0 or 1"),
        new(KernelAssertCategory.Size, "Bad IvlArray Size", "m_lSize Not <= m_lMaxSize"),
        new(KernelAssertCategory.Size, "Bad IvlArray Ptr", "When m_lSize > 0, m_pData must be nonNULL"),
        new(KernelAssertCategory.Flag, "Bad TangencyFlag Value", "m_bIgnoreTangency must equal 0 or 1"),
        new(KernelAssertCategory.Values, "Bad 1st Ivl Min Value", "CrvClassif->Ivl->Min Value != 1st CrvIvl->Ivl->Min Value"),
        new(KernelAssertCategory.Values, "Bad last Ivl Max Value", "CrvClassif->Ivl->Max Value != 1st CrvIvl->Ivl->Max Value"),
        new(KernelAssertCategory.Values, "MisMatched Ivl bound Values", "some CrvIvl[i]->Ivl->Max Value != CrvIvl[i+1]->Ivl->Min Value"),
        new(KernelAssertCategory.Pointer, "Missing DoingFillet Data", "When DoingFillet, m_cpOtherClassification must be nonNULL"),
        new(KernelAssertCategory.Flag, "Bad m_bTgtLoopsOnly Value", "m_bTgtLoopsOnly must be 0 or 1"),
        new(KernelAssertCategory.Pointer, "Bad m_pTgtLoop value", "a Loop of m_sTgtLoops list is not a Loop of m_cpFace"),
        new(KernelAssertCategory.Flag, "Bad m_bOKToSetTolerance Val", "m_bOKToSetTolerance must be 0 or 1"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> CurveInterval =
    [
        new(KernelAssertCategory.Pointer, "Bad CurveClass BackPtr", "m_pCurveClassification back pointer must be nonNULL"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PointClassification =
    [
        new(KernelAssertCategory.Values, "Bad m_ePointClass", "m_ePointClass == SM_PC_UNKNOWN when m_pObject != NULL"),
        new(KernelAssertCategory.Values, "Uninit SrcZoneTol3d", "m_sSrcZoneTol3d is Uninit"),
        new(KernelAssertCategory.Values, "Bad SrcZoneTol3d", "m_sSrcZoneTol3d is less than SM_EFF_ZERO"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Topology =
    [
        new(KernelAssertCategory.Pointer, "Owner", "m_pListOwner is in list"),
        new(KernelAssertCategory.Pointer, "Context", "m_pListOwner shares the same context"),
        new(KernelAssertCategory.Mark, "Mark", "m_lMark is less than context mark"),
        new(KernelAssertCategory.Mark, "Mark2", "m_lMark2 is less than context mark2"),
        new(KernelAssertCategory.Mark, "Mark3", "m_lMark3 is less than context mark3"),
        new(KernelAssertCategory.Pointer, "Equal Domain", "m_pNext is non-NULL"),
        new(KernelAssertCategory.Pointer, "Equal Domain", "m_pLast is non-NULL"),
        new(KernelAssertCategory.Pointer, "Linked List", "Circularly linked list corruption"),
        new(KernelAssertCategory.Pointer, "Counts", "Incorrect m_pList count"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> OwningTopology =
    [
        new(KernelAssertCategory.Pointer, "Null", "pTgt linked list is Non-NULL"),
        new(KernelAssertCategory.Pointer, "Back Pointer", "pTgt back pointer is valid"),
        new(KernelAssertCategory.Pointer, "Owner", "pTgt owner is valid"),
        new(KernelAssertCategory.Pointer, "List Length", "pTgt->m_pNext == pStart"),
        new(KernelAssertCategory.Pointer, "Context", "pTgt shares the same context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Edgeuse =
    [
        new(KernelAssertCategory.Pointer, "Bad Context", "Edgeuse and m_pSorLU have different contexts"),
        new(KernelAssertCategory.Pointer, "Bad Context", "Edgeuse and m_pCCW have different contexts"),
        new(KernelAssertCategory.Pointer, "Bad Context", "Edgeuse and m_pCW have different contexts"),
        new(KernelAssertCategory.Pointer, "Bad Context", "Edgeuse and m_pVU have different contexts"),
        new(KernelAssertCategory.Pointer, "Bad Context", "Edgeuse and m_pUVTrimCurve have different contexts"),
        new(KernelAssertCategory.Type, "Bad TYPE", "SmEdgeuse->m_tEdgeuseType and m_pSorLU have inconsistent type values"),
        new(KernelAssertCategory.Pointer, "Bad UVTrimCurve Owner", "EdgeuseUVTrimCurve->Owner != Edgeuse"),
        new(KernelAssertCategory.Geometric, "Bad UVTrimCurve", "Edgeuse->UVTrimCurve jumps across a periodic surface boundary"),
        new(KernelAssertCategory.Pointer, "Bad RadialPair Shell", "An Edgeuse/RadialEdgeuse pair not attached to same Shell"),
        new(KernelAssertCategory.Direction, "Warning 0.0 Angle Sector", "A TangentSector Edgeuse/RadialEdgeuse pair of SurfaceNormals point in opposite directions"),
        new(KernelAssertCategory.Direction, "Bad EdgeSector Normals", "An Edge->Edgeuse/RadialEdgeuse pair of SurfaceNormals don't consistently point into the sector"),
        new(KernelAssertCategory.Geometric, "Bad UVTrimCurve", "Edgeuse->UVTrimCurve has zero length"),
        new(KernelAssertCategory.Topological, "Bad Loop  Connection", "Edgeuse->GetLoop() obj doesn't contain this Edgeuse"),
        new(KernelAssertCategory.Topological, "Bad Shell Connection", "Edgeuse->GetShell() obj doesn't contain this Edgeuse"),
        new(KernelAssertCategory.Topological, "Bad LoopNeighbor Connection", "Edgeuse->m_pCCW->m_pCW Ptr != Edgeuse"),
        new(KernelAssertCategory.Topological, "Bad LoopNeighbor Connection", "Edgeuse->m_pCW->m_pCCW Ptr != Edgeuse"),
        new(KernelAssertCategory.Topological, "Bad Vertex Connection", "Edgeuse->m_pVU->GetLoopuse() Ptr != Edgeuse"),
        new(KernelAssertCategory.Topological, "Bad Loopuse Pointer", "Edgeuse m_tEdgeuseType is SmLoopuse_TYPE when m_pSorLU does not point to a Loopuse"),
        new(KernelAssertCategory.Topological, "Bad Shell Pointer", "Edgeuse m_tEdgeuseType is SmShell_TYPE when m_pSorLU does not point to a Shell"),
        new(KernelAssertCategory.Coincidence, "Bad Loop Connection Vertex", "Edgeuse/Edgeuse LoopNeighbor connection not made through a single Vertex (probably a coincident vertex pair)"),
        new(KernelAssertCategory.Pole, "Bad UVTrimCurve Near Pole", "UVTrimCurve ControlPolygon turns sharply to be tangent to nearby surface pole UV boundary.  The bad turn causes tessellation and other problems"),
        new(KernelAssertCategory.Cache, "Bad Edge/Face Cache", "Edgeuse cached Edge/Face Gap value is stale"),
        new(KernelAssertCategory.Pointer, "Bad MatedPair Face", "An Edgeuse/MateEdgeuse pair not attached to same Face"),
        new(KernelAssertCategory.Direction, "Bad RadialPair Orientations", "An Edgeuse/RadialEdgeuse pair do not have different Orientations"),
        new(KernelAssertCategory.Direction, "Bad MatedPair Orientations", "An Edgeuse/MateEdgeuse pair do not have different Orientations"),
        new(KernelAssertCategory.Parameterization, "Bad UVTrimCurve Parameterization", "An Edgeuse UVTrimCurve->Ivl != Edge->Ivl"),
        new(KernelAssertCategory.Parameterization, "Bad UVTrimCurve Parameterization", "An Edgeuse UVTrimCurve->Ivl NotContainedBy Edge->Curve->Ivl"),
        new(KernelAssertCategory.Geometric, "Bad Binormal Location", "An Edgeuse/RadialEdgeuse pair do not evaluate to the same binormal location"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Faceuse =
    [
        new(KernelAssertCategory.Pointer, "Context", "m_pF shares the same context"),
        new(KernelAssertCategory.Pointer, "Context", "m_pFUMate shares the same context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Vertexuse =
    [
        new(KernelAssertCategory.Pointer, "Bad Context Pointers", "this Vertexuse and its m_pSorLUorEU don't share the same context"),
        new(KernelAssertCategory.Type, "Bad Type Value", "this Vertexuse->m_tVertexuseType does not match the m_pSorLUorEU->m_tObjType value"),
        new(KernelAssertCategory.Cache, "Bad Vertex/Edge Cache", "Vertexuse cached Vertex/Edge Gap value is stale"),
        new(KernelAssertCategory.Cache, "Bad Vertex/Face Cache", "Vertexuse cached Vertex/Face Gap value is stale"),
        new(KernelAssertCategory.Geometric, "Bad Gap or Orientation", "Vertexuse->Sector has UV and 3d gaps exceeding XSectTol or Sector nearby interior not inside FaceSrf->UVDomain"),
        new(KernelAssertCategory.Topological, "Bad Missing Seam", "Vertexuse->Sector contains a FaceSrf->Seam not marked by SeamEdge"),
        new(KernelAssertCategory.Pointer, "vertexuse/faceuse", "Vertexuse must connect to Faceuse for LoopuseTypes and an EdgeuseTypes not connected to wires"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Vertex =
    [
        new(KernelAssertCategory.Geometric, "Bad Vertex Tol", "stored Vertex ZoneTol not equal the SmTol::Consistent Tolerance Model value"),
        new(KernelAssertCategory.Geometric, "Bad Vertex Gap", "Vertex-Face Gap exceeds XSectTol3d for one (or more) Faces"),
        new(KernelAssertCategory.Topological, "Bad Topology", "Related TopologyGraph Ptrs are not consistent for all Vertex->Vertexuses."),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Loop =
    [
        new(KernelAssertCategory.Pointer, "Bad Context", "Loop and m_pLU have different contexts"),
        new(KernelAssertCategory.NestedTest, "Bad SubTopology", "A Loop SubTopology Edge or Vertex object failed its AssertValid checks"),
        new(KernelAssertCategory.Geometric, "Bad Loop Orient", "A UpperLoopuse->Edgeuse's 'Inside' is Outside Surface Natural Boundary - loop may have wrong orientation"),
        new(KernelAssertCategory.Pointer, "Face->Loop", "Face->EdgeLoopuse must have at least 1 edgeuse and Face->VertexLoopuses must have no edgesuses"),
        new(KernelAssertCategory.Pointer, "Face->Loop", "Every loop->Loopuse->Edge must by used by both loop->loopuses"),
        new(KernelAssertCategory.Pointer, "Face->Loop", "both loop->loopuses must connect to the same number of loop->edges"),
        new(KernelAssertCategory.Pointer, "Face->Loop->Edgeuse lists", "The order of edgeuses in paired face->loopuses must match"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Loopuse =
    [
        new(KernelAssertCategory.Pointer, "MisMatched Context ptrs", "Loopuse and member m_pL contexts differ"),
        new(KernelAssertCategory.Pointer, "MisMatched Context ptrs", "Loopuse and member m_pLUMate contexts differ"),
        new(KernelAssertCategory.Pointer, "MisMatched Context ptrs", "Loopuse and member m_pEUorVU contexts differ"),
        new(KernelAssertCategory.Topological, "No Edgeuse or Vertexuse", "When Loopuse is used in a Faceuse, it must have a Vertexuse or Edgeuse"),
        new(KernelAssertCategory.Topological, "Bad Missing Seam", "a Loop->Vertexuse->Sector contains a FaceSrf->Seam not marked by SeamEdge"),
        new(KernelAssertCategory.Geometric, "Edgeuses out of tolerance", "Gaps between Loopuse Edgeuses are greater than XSectTol3d"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Region =
    [
        new(KernelAssertCategory.NestedTest, "Bad SubTopology", "A Region SubTopology Shell, Face, Loop, Edge, or Vertex object failed its AssertValid checks"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Shell =
    [
        new(KernelAssertCategory.Pointer, "Pointer", "m_pList is non-NULL"),
        new(KernelAssertCategory.Size, "SmVertexuse_TYPE", "sShellVertices has one vertex"),
        new(KernelAssertCategory.Size, "SmVertexuse_TYPE", "sWireEdges is empty "),
        new(KernelAssertCategory.Size, "SmVertexuse_TYPE", "sShellFaceuses is empty "),
        new(KernelAssertCategory.Pointer, "SmVertexuse_TYPE", "pVu share same context"),
        new(KernelAssertCategory.Type, "SmVertexuse_TYPE", "pVu is vertexuse type"),
        new(KernelAssertCategory.Pointer, "SmVertexuse_TYPE", "pVU->m_pSorLUorEU points back to this"),
        new(KernelAssertCategory.Pointer, "SmEdgeuse_TYPE", "pEu1 shares the same context"),
        new(KernelAssertCategory.Type, "SmEdgeuse_TYPE", "pEu1 is edgeuse type"),
        new(KernelAssertCategory.Pointer, "SmEdgeuse_TYPE", "pEu1->m_pSorLU points back to this"),
        new(KernelAssertCategory.Size, "SmEdgeuse_TYPE", "sShellVertices is empty"),
        new(KernelAssertCategory.Size, "SmEdgeuse_TYPE", "sShellFaceuses is empty"),
        new(KernelAssertCategory.Size, "SmEdgeuse_TYPE", "sEdgeuses1 and sEdgeuses2 share the same size"),
        new(KernelAssertCategory.Pointer, "SmEdgeuse_TYPE", "pEu1 shares same context"),
        new(KernelAssertCategory.Pointer, "SmEdgeuse_TYPE", "pEu2 shares same context"),
        new(KernelAssertCategory.Type, "SmEdgeuse_TYPE", "pEu1 is edgeuse"),
        new(KernelAssertCategory.Pointer, "SmEdgeuse_TYPE", "pEu1->m_pSorLU points back to this"),
        new(KernelAssertCategory.Type, "SmEdgeuse_TYPE", "pEu2 is edgeuse "),
        new(KernelAssertCategory.Pointer, "SmEdgeuse_TYPE", "pEu2->m_pSorLU points back to this "),
        new(KernelAssertCategory.Pointer, "SmFaceuse_TYPE", "pFu shares the same context"),
        new(KernelAssertCategory.Pointer, "SmFaceuse_TYPE", "pFu->m_pListOwner points back to this"),
        new(KernelAssertCategory.Size, "SmFaceuse_TYPE", "sFaceuses1 and sFaceuses2 are equal"),
        new(KernelAssertCategory.Size, "SmFaceuse_TYPE", "sShellFaceuses and sFaceuses2 are equal "),
        new(KernelAssertCategory.Size, "SmFaceuse_TYPE", "sShellVertices is empty "),
        new(KernelAssertCategory.Pointer, "SmFaceuse_TYPE", "sFaceuses1 shares the same context"),
        new(KernelAssertCategory.Pointer, "SmFaceuse_TYPE", "sFaceuses1->GetShell() points back to this"),
        new(KernelAssertCategory.Pointer, "SmFaceuse_TYPE", "sFaceuses2[ii]->GetShell() points back to this"),
        new(KernelAssertCategory.Pointer, "SmFaceuse_TYPE", "pEu shares the same context"),
        new(KernelAssertCategory.Pointer, "SmFaceuse_TYPE", "pShellRadial points back to this"),
        new(KernelAssertCategory.Pointer, "SmFaceuse_TYPE", "pEu and pEuRadial share the same edge"),
        new(KernelAssertCategory.Distance, "SmFaceuse_TYPE", "dDist < dTol"),
        new(KernelAssertCategory.Direction, "SmFaceuse_TYPE", "sThisEuTangent == -sRadialTangent"),
        new(KernelAssertCategory.Angle, "SmFaceuse_TYPE", "dNormAngle = dBiAngle - Pi"),
        new(KernelAssertCategory.NestedTest, "Bad SubTopology", "A Shell SubTopology Face, Loop, Edge, or Vertex object failed its AssertValid checks"),
        new(KernelAssertCategory.Pointer, "SmFaceuse_TYPE", "Faceuse->Loopuse is NULL"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PolyFace =
    [
        new(KernelAssertCategory.Pointer, "Bad CPolyFace Context", "this PolyFace->context not the same as its owner m_pCPolyFace->context"),
        new(KernelAssertCategory.Pointer, "Bad CPolyFace Back Pointer", "this PolyFace->m_pCPolyFace value equals this - it should point to a Composite PolyFace"),
        new(KernelAssertCategory.List, "Bad CPolyFace List", "this PolyFace not in its m_pCPolyFace->PolyFace list"),
        new(KernelAssertCategory.Pointer, "Bad Loop", "PolyFace->m_pList of PolyLoops is NULL - PolyFace should have at least 1 PolyLoop"),
        new(KernelAssertCategory.Pointer, "Bad Sibling PolyFace BackPtrs", "PolyFace->pNext->pLast != pPolyFace"),
        new(KernelAssertCategory.Pointer, "Bad Sibling PolyFace BackPtrs", "PolyFace->pLast->pNext != pPolyFace"),
        new(KernelAssertCategory.Topological, "Bad Loop Order", "PolyFace->1st PolyLoop orientation not SM_OT_SAME"),
        new(KernelAssertCategory.Topological, "Bad Loop Order", "PolyFace->After 1st PolyLoop orientation not SM_OT_OPPOSITE"),
        new(KernelAssertCategory.Topological, "Bad Loop Orienation", "PolyFace has more than 1 SM_OT_SAME oriented PolyLoops, must have just 1."),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> CPolyFace =
    [
        new(KernelAssertCategory.Pointer, "SmCPolyFace", "this m_pCPolyFace shares this pointer"),
        new(KernelAssertCategory.Pointer, "Member->m_pCPolyFace", "CPolyFace member must point to this CPolyFace"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PolyLoop =
    [
        new(KernelAssertCategory.Distance, "Bad Gap", "Gap Dist > dDistTol3d"),
        new(KernelAssertCategory.Pointer, "Bad Context", "m_pLastEndPolyVertex context != PolyLoop context"),
        new(KernelAssertCategory.Pointer, "Bad List member", "PolyLoop member Obj is not a PolyEdge or is NULL"),
        new(KernelAssertCategory.Closed, "Bad Closed PolyLoop", "PolyLoop->m_bClosed == FALSE, not TRUE"),
        new(KernelAssertCategory.Pointer, "Bad Back Ptrs", "pPolyLoop->pNext->pLast != this pPolyLoop"),
        new(KernelAssertCategory.Pointer, "Bad Back Ptrs", "pPolyLoop->pLast->pNext != this pPolyLoop"),
        new(KernelAssertCategory.Degenerate, "Some Coincident Vertices", "Some pPolyLoop->Vertices are within tol of one another"),
        new(KernelAssertCategory.Degenerate, "All Coincident Vertices", "All pPolyLoop->Vertices are within tol of one another"),
        new(KernelAssertCategory.Pointer, "Bad NULL Owner Pointer", "pPolyLoop->m_pListOwner SmPolyFace Ptr is NULL - PolyLoop is not part of a PolyFace"),
        new(KernelAssertCategory.Pointer, "Bad NULL Next Pointer", "pPolyLoop->m_pNext SmPolyLoop Ptr is NULL - probably PolyLoop is not part of a PolyFace"),
        new(KernelAssertCategory.Pointer, "Bad NULL Last Pointer", "pPolyLoop->m_pLast SmPolyLoop Ptr is NULL - probably PolyLoop is not part of a PolyFace"),
        new(KernelAssertCategory.Degenerate, "Warn Degenerate PolyFacePolyLoop with less than 3 PolyEdges", null),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PolyVertex =
    [
        new(KernelAssertCategory.Pointer, "Empty PolyEdge List", "PolyVertex not attached to a PolyEdge"),
        new(KernelAssertCategory.Pointer, "Context", "m_pPolyEdgeList has different context than PolyVertex"),
        new(KernelAssertCategory.Geometric, "Uninit Point", "Uninitialized PolyVertex Point"),
        new(KernelAssertCategory.Pointer, "Broken BackPtrs", "pPolyVertex->pNext->pLast != pPolyVertex"),
        new(KernelAssertCategory.Pointer, "Broken BackPtrs", "pPolyVertex->pLast->pNext != pPolyVertex"),
        new(KernelAssertCategory.Pointer, "Broken BackPtrs", "pPolyVertex->Edges->m_pPolyVertex != pPolyVertex"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PolyEdge =
    [
        new(KernelAssertCategory.Pointer, "Bad Back Pointer", "PolyEdge->m_pNextRadialE->m_pLastEdgeAtV != this pPolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Back Pointer", "PolyEdge->m_pLastEdgeAtV->m_pNextRadialE != this pPolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Back Pointer", "PolyEdge->m_pNextEdgeAtV->m_pLastEdgeAtV != this pPolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Back Pointer", "PolyEdge->m_pLastEdgeAtV->m_pNextEdgeAtV != this pPolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Linked List", "Radial Edge circular linked list corruption"),
        new(KernelAssertCategory.Pointer, "Bad Context", "PolyEdge->m_pNextEdgeAtV different context than this PolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Context", "PolyEdge->m_pLastRadialE different context than this PolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Context", "PolyEdge->m_pNextEdgeAtV different context than this PolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Context", "PolyEdge->m_pPrevEdgeAtV different context than this PolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Context", "PolyEdge->m_pPolyVertex shares the same context than this PolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Context", "PolyEdge->m_pNext (CCW) LoopNeighbor different context than this PolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Context", "PolyEdge->m_pLast (CW) LoopNeighbor different context than this PolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Back Pointer", "PolyEdge->m_pNext->m_pLast (PolyEdge->CCW->CW Loop Neighbors) != this SmPolyEdge"),
        new(KernelAssertCategory.Pointer, "Bad Back Pointer", "PolyEdge->m_pLast->m_pNext (PolyEdge->CW->CCW Loop Neighbors) != this SmPolyEdge"),
        new(KernelAssertCategory.Coincidence, "Bad Coincidence", "Zero Dihedral Angle between 2 PolyFaces across this PolyEdge and one of its Radial neighbors"),
        new(KernelAssertCategory.Pointer, "Bad NULL Pointer", "PolyEdge->m_pNextRadialE == NULL, should be part of closed PtrLoop"),
        new(KernelAssertCategory.Pointer, "Bad NULL Pointer", "PolyEdge->m_pLastRadialE == NULL, should be part of closed PtrLoop"),
        new(KernelAssertCategory.Pointer, "Bad NULL Pointer", "PolyEdge->m_pNextEdgeAtV == NULL, should be part of closed PtrLoop"),
        new(KernelAssertCategory.Pointer, "Bad NULL Pointer", "PolyEdge->m_pPrevEdgeAtV == NULL, should be part of closed PtrLoop"),
        new(KernelAssertCategory.Pointer, "Bad NULL Pointer", "PolyEdge->m_pNext (CCW) LoopNeighbor == NULL, should be part of closed PtrLoop"),
        new(KernelAssertCategory.Pointer, "Bad NULL Pointer", "PolyEdge->m_pLast (CW) LoopNeighbor  == NULL, should be part of closed PtrLoop"),
        new(KernelAssertCategory.Pointer, "Bad NULL Pointer", "PolyEdge->m_pStartPolyVertex == NULL, PolyEdge has no Start position"),
        new(KernelAssertCategory.Degenerate, "Bad Degenerate Line", "PolyEdge length is zero"),
        new(KernelAssertCategory.Coincidence, "Bad Coincidence", "Two PolyEdges share PolyVertices but are not Radial Partners"),
        new(KernelAssertCategory.Degenerate, "Warn Short Line", "PolyEdge length too short - EndPolyVertices are within tolerance to one another"),
        new(KernelAssertCategory.Pointer, "Bad NULL Pointer", "PolyEdge->m_pListOwner PolyLoop Ptr == NULL"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PolyRegion =
    [
        new(KernelAssertCategory.Pointer, "Null", "pShell is non-NULL"),
        new(KernelAssertCategory.Pointer, "Broken BackPtrs", "pPolyFace->pNext->pLast != pPolyFace"),
        new(KernelAssertCategory.Pointer, "Broken BackPtrs", "pPolyFace->pLast->pNext != pPolyFace"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PolyShell =
    [
        new(KernelAssertCategory.Pointer, "Null", "pFace is non-NULL"),
        new(KernelAssertCategory.Pointer, "Broken BackPtrs", "pPolyFace->pNext->pLast != pPolyFace"),
        new(KernelAssertCategory.Pointer, "Broken BackPtrs", "pPolyFace->pLast->pNext != pPolyFace"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> PolyBrep =
    [
        new(KernelAssertCategory.Pointer, "Context", "m_pPolyVertexListHead shares the same context"),
        new(KernelAssertCategory.Pointer, "Context", "m_pCPolyFaceListHead shares the same context"),
        new(KernelAssertCategory.Pointer, "Null", "pRegion is non-NULL"),
        new(KernelAssertCategory.Pointer, "Null", "NULL PolyVertexPtr in PolyVertex list"),
        new(KernelAssertCategory.Pointer, "Null", "NULL CPolyFace in CPolyFace list"),
        new(KernelAssertCategory.Coincidence, "Coincidence", "Coincident Topology"),
        new(KernelAssertCategory.Geometric, "Uniform 2d/3d", "Mixed 2d and 3d PolyVertex position spaces"),
        new(KernelAssertCategory.Coincidence, "Coincident PolyVerts", "Coincidence PolyVertices"),
        new(KernelAssertCategory.Geometric, "Intersecting PolyEdges", "PolyEdges intersect one another"),
        new(KernelAssertCategory.Topological, "Vertex List duplicate entry", "PolyVertex listed multiple times on m_pVertexListHead"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> TrimmingCheckLoopForMiniHourglass =
    [
        new(KernelAssertCategory.Geometric, "Small Closed Edge", "Signal as a problem any closed edge whose length is less than tol"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> TrimmingCheckTessellation =
    [
        new(KernelAssertCategory.Geometric, "tessellation", "This face could not be tessellated by NLib "),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> TrimmingCheckFace =
    [
        new(KernelAssertCategory.Pointer, "Loop", "Face has no Loops"),
        new(KernelAssertCategory.Geometric, "UVTrimCurve", "Info only: Face has edges without UVTrimCurves"),
        new(KernelAssertCategory.Geometric, "Loop Orientation", "unable to compute loop orientation for Face Loop"),
        new(KernelAssertCategory.Geometric, "Loop Orientation", "Face Loop has bad orientation"),
        new(KernelAssertCategory.Geometric, "Loop Orientation", "Face Loop has zero area"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> TrimmingCheckLoop =
    [
        new(KernelAssertCategory.Geometric, "Edge/Edge Gap", "Gap between edge endPoints exceeds tolerance"),
        new(KernelAssertCategory.Domain, "UVEdge/UVEdge Gap", "too large U Dir gap between loop Edge endPoints that are not on a singularity"),
        new(KernelAssertCategory.Domain, "UVEdge/UVEdge Gap", "too large V Dir gap between loop Edge endPoints that are not on a singularity"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> CrvInVolume =
    [
        new(KernelAssertCategory.NestedTest, "Base Curve", "BaseCurve must pass AssertValid"),
        new(KernelAssertCategory.NestedTest, "Compounding Volume", "Compounding Volume must pass AssertValid"),
        new(KernelAssertCategory.Cache, "Inconsistent Cache", "Cached breaks and associated continuities must be consistent"),
        new(KernelAssertCategory.Pointer, "Bad BaseCurve Owner", "When owned, BaseCurve owner must be this SmCrvInVolume object"),
        new(KernelAssertCategory.Pointer, "Bad BaseVolume Owner", "When owned, BaseVolume owner must be this SmCrvInVolume object"),
        new(KernelAssertCategory.Pointer, "Bad BaseCurve Context", "When owned, BaseCurve->context must be this SmCrvInVolume->context"),
        new(KernelAssertCategory.Pointer, "Bad BaseVolume Context", "When owned, BaseVolume->context must be this SmCrvInVolume->context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> SrfInVolume =
    [
        new(KernelAssertCategory.NestedTest, "Base Surface", "Base Surface must pass AssertValid"),
        new(KernelAssertCategory.NestedTest, "Compounding Volume", "Compounding Volume must pass AssertValid"),
        new(KernelAssertCategory.Pointer, "Bad BaseSurface Owner", "When owned, BaseSurface owner must be this SmSrfInVolume object"),
        new(KernelAssertCategory.Pointer, "Bad BaseVolume Owner", "When owned, BaseVolume owner must be this SmSrtInVolume object"),
        new(KernelAssertCategory.Pointer, "Bad BaseSurface Context", "When owned, BaseSurface context must be this SmSrfInVolume context"),
        new(KernelAssertCategory.Pointer, "Bad BaseVolume Context", "When owned, BaseVolume context must be this SmSrtInVolume context"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Volume =
    [
        new(KernelAssertCategory.NestedTest, "Contained NextMap", "Contained NextMap does not pass AssertValid"),
        new(KernelAssertCategory.NestedTest, "Contained OrientMap", "Contained OrientMap does not pass AssertValid"),
        new(KernelAssertCategory.NestedTest, "Contained InvOrientMap", "Contained InvOrientMap does not pass AssertValid"),
        new(KernelAssertCategory.NestedProperty, "Simple OrientMap", "Contained OrientMap->m_pNextMap is not NULL"),
        new(KernelAssertCategory.NestedProperty, "Simple OrientMap", "Contained OrientMap->m_pOrientMap is not NULL"),
        new(KernelAssertCategory.NestedProperty, "Simple OrientMap", "Contained OrientMap->m_pInvOrientMap is not NULL"),
        new(KernelAssertCategory.NestedProperty, "Simple InvOrientMap", "Contained InvOrientMap->m_pNextMap is not NULL"),
        new(KernelAssertCategory.NestedProperty, "Simple InvOrientMap", "Contained InvOrientMap->m_pOrientMap is not NULL"),
        new(KernelAssertCategory.NestedProperty, "Simple InvOrientMap", "Contained InvOrientMap->m_pInvOrientMap is not NULL"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> BSplineVolume =
    [
        new(KernelAssertCategory.Pointer, "Null", "m_pNurb is non-NULL"),
        new(KernelAssertCategory.NestedTest, "Validity Tests", "Volume failed PassesValidityCheck() call"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> Transform =
    [
        new(KernelAssertCategory.Unknown, "UNKNOWN", "No constraints on m_adT to check for yet"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> BendVolume =
    [
        new(KernelAssertCategory.UnitVector, "unit-vector", "BendAxis has to be unit lenghth"),
        new(KernelAssertCategory.UnitVector, "unit-vector", "BendMidDir has to be unit lenghth"),
        new(KernelAssertCategory.UnitVector, "unit-vector", "BendBinormal has to be unit lenghth"),
        new(KernelAssertCategory.Geometric, "orthogonal", "Bend Axis/StartDir/Binormal must be mutually orthoganal"),
        new(KernelAssertCategory.Geometric, "orthogonal", "Bend Axis/StartDir/Binormal must be right handed"),
        new(KernelAssertCategory.Geometric, "Positive-Distance", "Bend NeutralDistance must be PositiveDefinite"),
        new(KernelAssertCategory.Geometric, "Positive-Tolerance", "Bend SingularityTol must be PositiveDefinite"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> TwistVolume =
    [
        new(KernelAssertCategory.UnitVector, "unit-vector", "TwistAxis has to be unit lenghth"),
        new(KernelAssertCategory.UnitVector, "unit-vector", "TwistMidDir has to be unit lenghth"),
        new(KernelAssertCategory.UnitVector, "unit-vector", "TwistBinormal has to be unit lenghth"),
        new(KernelAssertCategory.Geometric, "orthogonal", "Twist Axis/StartDir/Binormal must be mutually orthoganal"),
        new(KernelAssertCategory.Geometric, "orthogonal", "Twist Axis/StartDir/Binormal must be right handed"),
        new(KernelAssertCategory.Geometric, "NonZero", "Twist PeriodDistance abs value has to be greater than PeriodMinDist"),
    ];

    private static readonly ImmutableArray<KernelAssertLabel> UnbendVolume =
    [
        new(KernelAssertCategory.UnitVector, "unit-vector", "UnbendAxis has to be unit lenghth"),
        new(KernelAssertCategory.UnitVector, "unit-vector", "UnbendMidDir has to be unit lenghth"),
        new(KernelAssertCategory.UnitVector, "unit-vector", "UnbendBinormal has to be unit lenghth"),
        new(KernelAssertCategory.Geometric, "orthogonal", "Unbend Axis/StartDir/Binormal must be mutually orthoganal"),
        new(KernelAssertCategory.Geometric, "orthogonal", "Unbend Axis/StartDir/Binormal must be right handed"),
        new(KernelAssertCategory.Geometric, "Positive-Distance", "Unbend NeutralDistance must be PositiveDefinite"),
        new(KernelAssertCategory.Geometric, "Positive-Tolerance", "Unbend SingularityTol must be PositiveDefinite"),
    ];
}
