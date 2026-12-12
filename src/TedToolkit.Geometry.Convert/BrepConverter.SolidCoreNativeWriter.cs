using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    /// <summary>Creates an SCBREP05 file for supported points, wires, spline sheets, or closed solids.</summary>
    /// <param name="record">The portable geometry. An isolated point has one vertex shell in the exterior region.
    /// A line wire has one directed segment, a connected nonbranching open path, or a noncollinear triangle in one exterior shell.
    /// Each segment uses [0, 1].
    /// Its shell member order and each segment direction are retained.
    /// A polyline wire has one edge on a positive-width portion of its authored segment-index range.
    /// A circular wire keeps its complete held quadratic rational form and circle label.
    /// A polyline or circular wire belongs to one exterior shell and has two distinct endpoint vertices or one circular seam vertex.
    /// An elliptical wire has one open edge in one exterior shell, with its ellipse label and complete held quadratic rational span.
    /// A plane/plane intersection wire has one open edge in one exterior shell, with ordered affine supports and an authored polyline leader.
    /// A sheet shell lists both face sides or the single natural side.
    /// A closed planar body has one rectangular shell shared with the exterior. A second rectangular shell
    /// may bound one strictly enclosed void in the same material region.
    /// A straight triangular prism has two triangular caps and three rectangular sides on orthogonal plane charts.
    /// Its primary face sides follow their natural support orientations and it has nine directed linear edges on [0, 1].
    /// A right square pyramid has one square base, an apex centered above it, and four triangular sides.
    /// Its primary face sides are natural, with orthogonal planar charts and directed linear edges on [0, 1].
    /// A planar compound has two rectangular solids, each with its own material region. Their model-space
    /// bounds must be strictly separated along a world axis beyond the combined boundary allowance.
    /// A full cylinder has an unshifted circumference chart and two single-rim caps.
    /// A capped line-profile placed revolution retains its independent wall chart, its planar cap charts, and their authored trims.
    /// A D-prism has one half-turn cylindrical wall, two semicircular caps, and one planar diameter face.
    /// A hollow cylinder has coaxial full outer and bore charts, two straight seams,
    /// and two planar annular caps with an outer and an inner rim.
    /// A hollow cylinder sector has matching quarter-turn or half-turn walls, two planar
    /// annular-sector caps and two radial rectangular ends, with the stored rim clocks retained.
    /// A frustum has a complete unit circumference chart, a straight seam and two positive-radius disk caps.
    /// A cone with one disk cap has the same unit circumference chart. Its native rational controls must decode
    /// to an exactly constant apex row. An affine spline may carry the original parameter interval of its seam.
    /// A sphere has one full positive quadratic sphere chart with unit U and V domains, a shared meridian edge and two pole vertices.
    /// A ring torus has one full positive quadratic chart with unit U and V domains, zero tube phase, and two closed seam edges at one vertex.</param>
    /// <returns>The native geometry file with its modeled charts and supported geometry labels.</returns>
    /// <remarks>Edges and vertices follow the native first-appearance order. The file has no authored application metadata.
    /// An operational screw definition requires identity axis maps and placement and is certified on read-back.
    /// An exchange-only label requires the same stored spline and chart after native encoding.
    /// The native format carries face tolerance through the boundary tolerances.
    /// All wire vertices and edges inherit at least the body tolerance. When it is zero, the smallest wire zone supplies the exported body tolerance.
    /// An isolated vertex inherits at least the body tolerance and supplies the exported body tolerance when the input body tolerance is zero.</remarks>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The record fails topology or geometric validation.</exception>
    /// <exception cref="NotSupportedException">The geometry, topology or labels are outside the supported native export scope.</exception>
    public static SolidCoreNativeBrepFile ToSolidCoreNative(BrepRecord record) => ToSolidCoreNative(record, preserveBoundaries: false);

    /// <summary>Creates an SCBREP05 file with the requested native boundary-preservation flag.</summary>
    /// <param name="record">The portable geometry. The supported forms are the same as for <see cref="ToSolidCoreNative(BrepRecord)"/>.</param>
    /// <param name="preserveBoundaries">Whether the native file requests preservation of authored boundaries.</param>
    /// <returns>The native geometry file.</returns>
    /// <inheritdoc cref="ToSolidCoreNative(BrepRecord)" path="/exception"/>
    public static SolidCoreNativeBrepFile ToSolidCoreNative(BrepRecord record, bool preserveBoundaries)
    {
        ArgumentNullException.ThrowIfNull(record);
        if (!record.Shells.IsDefault && record.Shells is [{ Vertex: not null }])
            return SolidCoreGeometryWriter.WriteIsolatedVertex(record, preserveBoundaries);
        if (!record.Shells.IsDefault && record.Shells is [{ Vertex: null, Faces.IsDefaultOrEmpty: true, WireEdges.IsDefaultOrEmpty: false }])
            return SolidCoreGeometryWriter.WriteStandaloneWire(record, preserveBoundaries);
        if (!record.Regions.IsDefault && record.Regions.Length == 2 && !record.Faces.IsDefault && record.Faces.Length == 2 &&
            record.Faces.Any(face => face is { SurfaceLabel: ConeSurfaceRecord }))
            return SolidCoreGeometryWriter.WriteClosedApexCone(record, preserveBoundaries);
        if (!record.Regions.IsDefault && record.Regions.Length == 2 &&
            !record.Faces.IsDefault && record.Faces.Length == 3)
        {
            if (record.Faces.Any(face => face.SurfaceLabel is PlacedRevolutionSurfaceRecord))
                return SolidCoreGeometryWriter.WriteClosedPlacedRevolution(record, preserveBoundaries);
            return record.Faces.Any(face => face is { SurfaceLabel: ConeSurfaceRecord })
                ? SolidCoreGeometryWriter.WriteClosedFrustum(record, preserveBoundaries)
                : SolidCoreGeometryWriter.WriteClosedCylinder(record, preserveBoundaries);
        }
        if (!record.Regions.IsDefault && record.Regions.Length == 2 &&
            !record.Faces.IsDefault && record.Faces.Length == 4 &&
            record.Faces.Count(face => face is { SurfaceLabel: CylinderSurfaceRecord }) == 2)
            return SolidCoreGeometryWriter.WriteClosedAnnularCylinder(record, preserveBoundaries);
        if (!record.Regions.IsDefault && record.Regions.Length == 2 &&
            !record.Faces.IsDefault && record.Faces.Length == 4 && !record.Edges.IsDefault && record.Edges.Length == 6 &&
            record.Faces.Count(face => face is { SurfaceLabel: CylinderSurfaceRecord }) == 1)
            return SolidCoreGeometryWriter.WriteClosedDPrism(record, preserveBoundaries);
        if (!record.Regions.IsDefault && record.Regions.Length == 2 &&
            !record.Faces.IsDefault && record.Faces.Length == 6 &&
            record.Faces.Count(face => face is { SurfaceLabel: CylinderSurfaceRecord }) == 2)
            return SolidCoreGeometryWriter.WriteClosedAnnularSector(record, preserveBoundaries);
        if (!record.Regions.IsDefault && record.Regions.Length == 2 && !record.Faces.IsDefault &&
            record.Faces is [{ } singleFace])
        {
            if (singleFace.SurfaceLabel is SphereSurfaceRecord)
                return SolidCoreGeometryWriter.WriteClosedSphere(record, preserveBoundaries);
            if (singleFace.SurfaceLabel is TorusSurfaceRecord)
                return SolidCoreGeometryWriter.WriteClosedTorus(record, preserveBoundaries);
        }
        return !record.Regions.IsDefault && (record.Regions.Length == 2 || record.Regions is
            [
                { IsExterior: true, IsVoid: false, Shells.Length: 1 },
                { IsExterior: false, IsVoid: false, Shells.Length: 2 },
                { IsExterior: false, IsVoid: true, Shells.Length: 1 },
            ] || SolidCoreGeometryWriter.HasSeparatedPlanarOwnership(record))
            ? SolidCoreGeometryWriter.WriteClosedPlanarBody(record, preserveBoundaries)
            : SolidCoreGeometryWriter.WriteSheet(record, preserveBoundaries);
    }
}
