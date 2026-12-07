// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/sweep.rs::{loft_to_point,loft_to_point_tangent,loft_to_point_through} and solidcore/src/sweep/point_dome.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private const double PointLoftTolerance = 1e-6;

    /// <summary>Builds a solid loft from one planar boundary to an apex tangent to a plane parallel to the base.</summary>
    /// <param name="section">The bounded line, arc, or spline pieces in closed-loop traversal order.</param>
    /// <param name="apex">The finite point above or below the base plane.</param>
    /// <param name="cancellationToken">Cancels curve preparation and sewing.</param>
    /// <returns>A manifold solid with a planar base and one rational wall per boundary piece.</returns>
    /// <remarks>Each wall leaves the base along its normal and reaches the apex tangentially. The apex's projection can lie outside the base.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The section count or apex coordinates exceed the supported range.</exception>
    /// <exception cref="ArgumentException">The section is invalid, or the apex cannot be proved off the base plane.</exception>
    /// <exception cref="ArithmeticException">The rational walls cannot be represented or sewn into a solid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static Brep CreateTangentLoftToPoint(ReadOnlySpan<ICurve3d> section, Point3d apex, CancellationToken cancellationToken = default) =>
        BuildCurvedLoftToPoint(section, apex, tangentTip: true, cancellationToken);

    /// <summary>Builds a solid loft with straight rulings from a planar curve loop to a sharp apex.</summary>
    /// <param name="section">The ordered boundary segments, arcs, and bounded splines.</param>
    /// <param name="apex">The finite point above or below the base plane.</param>
    /// <param name="cancellationToken">Cancels curve preparation and sewing.</param>
    /// <returns>The closed solid with planar triangles on line segments and ruled walls on curved pieces.</returns>
    /// <inheritdoc cref="CreateTangentLoftToPoint" path="/exception"/>
    public static Brep CreateRuledLoftToPoint(ReadOnlySpan<ICurve3d> section, Point3d apex, CancellationToken cancellationToken = default) =>
        BuildCurvedLoftToPoint(section, apex, tangentTip: false, cancellationToken);

    /// <summary>Builds a closed loft from a planar base through ordered sections to a common apex.</summary>
    /// <param name="sections">At least two sections with corresponding curves in the same traversal order. The first section is planar.</param>
    /// <param name="apex">The finite point above or below the base plane.</param>
    /// <param name="sectionParameters">The increasing sites of the sections and apex, starting at zero and ending at one.</param>
    /// <param name="cancellationToken">Cancels section preparation and sewing.</param>
    /// <returns>A manifold solid with a planar base and one skinned wall per column of corresponding curves.</returns>
    /// <remarks>The loft degree is at most three. Neighbouring walls must sew along their interpolated boundary curves.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The section count or apex coordinates exceed the supported range.</exception>
    /// <exception cref="ArgumentException">The sections or sites are invalid, or the apex cannot be proved off the base plane.</exception>
    /// <exception cref="ArithmeticException">The loft cannot be represented or sewn into a solid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static Brep CreateLoftToPointThrough(ReadOnlySpan<ImmutableArray<ICurve3d>> sections, Point3d apex,
        ReadOnlySpan<double> sectionParameters, CancellationToken cancellationToken = default)
    {
        if (sections.Length is < 2 or > 4096)
            throw new ArgumentOutOfRangeException(nameof(sections));
        if (!IsPortableLoftPoint(apex))
            throw new ArgumentOutOfRangeException(nameof(apex));
        if (sectionParameters.Length != sections.Length + 1 || sectionParameters[0] != 0 || sectionParameters[^1] != 1)
            throw new ArgumentException("Supply one loft site per section and apex, from zero to one.", nameof(sectionParameters));
        for (var i = 1; i < sectionParameters.Length; i++)
            if (!(sectionParameters[i] > sectionParameters[i - 1]))
                throw new ArgumentException("The loft sites must be strictly increasing.", nameof(sectionParameters));

        var count = sections[0].AsSpan().Length;
        if (count == 0 || (long)count * sections.Length > 400_000)
            throw new ArgumentException("The number of section curves is outside the supported range.", nameof(sections));
        var rows = new BSplineCurve[sections.Length][];
        for (var i = 0; i < rows.Length; i++)
        {
            if (sections[i].AsSpan().Length != count)
                throw new ArgumentException("All loft sections must have the same number of curves.", nameof(sections));
            rows[i] = ReadPointLoftSection(sections[i].AsSpan(), cancellationToken);
        }

        var faces = new Brep[count + 1];
        (faces[0], _) = CreatePointLoftBase(rows[0], apex, cancellationToken);
        var column = new BSplineCurve[rows.Length + 1];
        var options = new SurfaceLoftOptions(SurfaceParameterAxis.V);
        for (var i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var j = 0; j < rows.Length; j++)
                column[j] = rows[j][i];
            column[^1] = CollapseLoftProfile(column[0], apex);
            var (wall, _) = BSplineSurface.CreateLoft(column, options, sectionParameters);
            faces[i + 1] = CreateSurfaceSheet(wall, tolerance: PointLoftTolerance);
        }
        // A sewn corner can share its position with a differently paced wall trim.
        return SewPointLoft(faces, cancellationToken).MatchSewnTrimIntervals(0, cancellationToken, makePortable: true);
    }

    private static Brep BuildCurvedLoftToPoint(ReadOnlySpan<ICurve3d> section, Point3d apex, bool tangentTip,
        CancellationToken cancellationToken)
    {
        if (section.Length is < 1 or > 16_384)
            throw new ArgumentOutOfRangeException(nameof(section));
        if (!IsPortableLoftPoint(apex))
            throw new ArgumentOutOfRangeException(nameof(apex));
        cancellationToken.ThrowIfCancellationRequested();

        var rim = ReadPointLoftSection(section, cancellationToken);
        var faces = new Brep[rim.Length + 1];
        var (cap, axis) = CreatePointLoftBase(rim, apex, cancellationToken);
        faces[0] = cap;
        for (var i = 0; i < rim.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (tangentTip)
            {
                if (!DomeSurfaces.TryCreateTangentTipPatch(rim[i], apex, axis, out var wall))
                    throw new ArithmeticException("The tangent wall's rational net exceeds double precision.");
                faces[i + 1] = CreateSurfaceSheet(wall, tolerance: PointLoftTolerance);
            }
            else
                faces[i + 1] = CreateRuledLoftWall(section[i], rim[i], apex, cancellationToken);
        }
        return SewPointLoft(faces, cancellationToken);
    }

    private static BSplineCurve[] ReadPointLoftSection(ReadOnlySpan<ICurve3d> section, CancellationToken token)
    {
        var rim = new BSplineCurve[section.Length];
        for (var i = 0; i < rim.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            rim[i] = ReadSweepSpline(section[i], PointLoftTolerance, nameof(section));
            foreach (var point in rim[i].ControlPoints)
                if (!IsPortableLoftPoint(point))
                    throw new ArgumentException("The section's control coordinates exceed the supported range.", nameof(section));
        }
        return rim;
    }

    private static (Brep Face, Vector3d Normal) CreatePointLoftBase(BSplineCurve[] rim, Point3d apex, CancellationToken token)
    {
        if (SweepPathQueries.CompareClosedLoop(rim, PointLoftTolerance) != ToleranceVerdict.Yes ||
            !CurvePlanarity.TryGetPlane(rim, PointLoftTolerance, out var plane))
            throw new ArgumentException("The base must form one ordered closed planar loop.", "section");
        if (CurvePlanarity.ComparePointOutsideProfileSlab(rim, apex, relativeTolerance: 1e-9) != ToleranceVerdict.Yes)
            throw new ArgumentException("The apex must be proved outside the section plane slab.", nameof(apex));

        var cap = CreatePlanarFaces(rim, PointLoftTolerance, token);
        if (cap.Faces.Length != 1 || cap.GetFace(new(0)).Loops.Length != 1)
            throw new ArgumentException("The base must bound one planar face with a single loop.", "section");
        return (cap, plane.Plane.Normal);
    }

    private static Brep SewPointLoft(Brep[] faces, CancellationToken token)
    {
        var solid = BrepStitcher.StitchAndOrientWithReport(faces, PointLoftTolerance, token).Body;
        if (!solid.IsManifoldSolid || solid.GetMaterialCensus() != (1, 0))
            throw new ArithmeticException("The loft did not sew into one manifold solid.");
        return solid;
    }

    private static Brep CreateRuledLoftWall(ICurve3d input, BSplineCurve rim, Point3d apex, CancellationToken token)
    {
        if (input is LineSegment3d line)
            return CreatePlanarFaces([line, new LineSegment3d(line.End, apex), new LineSegment3d(apex, line.Start)], PointLoftTolerance, token);
        var surface = BSplineSurface.CreateRuledBand(rim, CollapseLoftProfile(rim, apex)).SwapUV();
        return CreateSurfaceSheet(surface, tolerance: PointLoftTolerance);
    }

    private static BSplineCurve CollapseLoftProfile(BSplineCurve rim, Point3d apex)
    {
        var points = new Point3d[rim.ControlPoints.Length];
        Array.Fill(points, apex);
        return BSplineCurve.FromControlNet(rim.Degree, points, rim.Knots, rim.Weights);
    }
}
