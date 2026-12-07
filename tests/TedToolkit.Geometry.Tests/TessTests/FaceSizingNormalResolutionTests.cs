// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the raw normal rule in solidcore-tess/src/mesher/size.rs::face_size and src/vec.rs::normalized.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class FaceSizingNormalResolutionTests
{
    private const double Radius = 3;
    private const double Height = 5;
    private const double ChartScale = 1 << 20;

    /// <summary>Uses the body size when only the cylinder's chart changes enough to make its sizing normals too small.</summary>
    [Test]
    public async Task Should_use_the_body_size_when_a_rescaled_cylinder_has_no_resolved_sizing_normals()
    {
        var ordinary = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, Radius, Height));
        var wall = ordinary.Faces.IndexOf(ordinary.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord));
        var seam = ordinary.Edges.IndexOf(ordinary.Edges.Single(edge => edge.Curve is SegmentRecord));
        var widened = WidenWallChart(ordinary, wall);
        widened.ValidateTopology(requireMatchingTrimParameters: true);

        var wallId = new BrepFaceId(wall);
        var sourceSurface = BrepConverter.ToKernel(ordinary).GetFace(wallId).Surface;
        var widenedSurface = BrepConverter.ToKernel(widened).GetFace(wallId).Surface;
        var uv = sourceSurface.ActiveSurfaceBounds.Midpoint;
        var (sourcePoint, sourceU, sourceV) = sourceSurface.EvaluateWithDerivatives(uv.X, uv.Y);
        var (widenedPoint, widenedU, widenedV) = widenedSurface.EvaluateWithDerivatives(uv.X * ChartScale, uv.Y * ChartScale);
        await Assert.That(widenedPoint.OffsetFrom(sourcePoint).Length).IsLessThan(1e-12);
        await Assert.That(Math.Sqrt(sourceU.Cross(sourceV).LengthSquared)).IsGreaterThan(1e-9);
        await Assert.That(Math.Sqrt(widenedU.Cross(widenedV).LengthSquared)).IsLessThan(1e-9);
        await Assert.That(SurfaceMeshSizing.TryNormal(widenedU, widenedV, out var normal)).IsTrue();
        await Assert.That(normal.Length).IsEqualTo(1d).Within(1e-12);
        var ordinarySizing = SurfaceMeshSizing.MeasureFace(sourceSurface, measureCurvature: true);
        var widenedSizing = SurfaceMeshSizing.MeasureFace(widenedSurface, measureCurvature: true);
        await Assert.That(ordinarySizing.Curvature).IsEqualTo(1d / Radius).Within(1e-9);
        await Assert.That(widenedSizing.Curvature).IsEqualTo(0d);
        await Assert.That(widenedSizing.Speed).IsEqualTo(new Vector2d(1, 1));

        var options = new BrepTessellationOptions(.01) { UseFaceSizing = true };
        var ordinaryMesh = BrepTessellator.TessellateAll(ordinary, options);
        var widenedMesh = BrepTessellator.TessellateAll(widened, options);
        var normalSeam = ReadSeam(ordinaryMesh);
        var wideSeam = ReadSeam(widenedMesh);
        var observations = await SolidCoreReference.ReadObservations("mesh_sizing", "TEDTOOLKIT_MESH_SIZING_SOLIDCORE_REFERENCE");
        var savedSeam = observations["cylinder-chord"];
        await Assert.That(normalSeam.Length * 3).IsEqualTo(savedSeam.Length);
        for (var i = 0; i < normalSeam.Length; i++)
        {
            await GeometryAssert.Close(normalSeam[i].X, savedSeam[3 * i], "cylinder-chord X");
            await GeometryAssert.Close(normalSeam[i].Y, savedSeam[3 * i + 1], "cylinder-chord Y");
            await GeometryAssert.Close(normalSeam[i].Z, savedSeam[3 * i + 2], "cylinder-chord Z");
        }

        // The body-derived target is between 5/3 and 5/2, so the seam takes three equal divisions.
        await Assert.That(wideSeam.Length).IsEqualTo(4);
        for (var i = 0; i < wideSeam.Length; i++)
        {
            await Assert.That(wideSeam[i].X).IsEqualTo(Radius).Within(1e-12);
            await Assert.That(wideSeam[i].Y).IsEqualTo(0d).Within(1e-12);
            await Assert.That(wideSeam[i].Z).IsEqualTo(i * (Height / 3)).Within(1e-12);
        }

        foreach (var mesh in new[] { ordinaryMesh, widenedMesh })
        {
            var incidence = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That(incidence.OpenEdges).IsEqualTo(0);
            await Assert.That(incidence.InvalidEdges).IsEqualTo(0);
            await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
        }

        Coordinate3[] ReadSeam(BrepMesh mesh) =>
            mesh.EdgeVertices[seam].Select(index => mesh.Vertices[index]).OrderBy(point => point.Z).ToArray();
    }

    /// <summary>Includes derivative speeds only when the magnitude of the raw partial cross product exceeds the cutoff.</summary>
    [Test]
    [Arguments(.99e-9, false)]
    [Arguments(1.01e-9, true)]
    public async Task Should_average_speeds_only_for_resolved_sizing_normals(double crossMagnitude, bool resolved)
    {
        var height = crossMagnitude / 2;
        var surface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, height, 0), new(2, 0, 0), new(2, height, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);

        var (curvature, speed) = SurfaceMeshSizing.MeasureFace(surface, measureCurvature: false);

        await Assert.That(curvature).IsEqualTo(0d);
        await Assert.That(speed.X).IsEqualTo(resolved ? 2d : 1d).Within(1e-14);
        await Assert.That(speed.Y).IsEqualTo(resolved ? height : 1d).Within(1e-20);
    }

    private static BrepRecord WidenWallChart(BrepRecord record, int wall)
    {
        var face = record.Faces[wall];
        var form = face.Surface!;
        var wideForm = form with
        {
            KnotsU = [.. form.KnotsU.Select(knot => knot * ChartScale)],
            KnotsV = [.. form.KnotsV.Select(knot => knot * ChartScale)],
        };
        var wideFace = face with
        {
            Surface = wideForm,
            ModeledDomain = face.ModeledDomain is { } d
                ? new FaceDomainRecord(d.UStart * ChartScale, d.VStart * ChartScale, d.UEnd * ChartScale, d.VEnd * ChartScale)
                : null,
        };
        var loopId = face.Loops.Single();
        var loop = record.Loops[loopId];
        var wideLoop = loop with
        {
            Trims = [.. loop.Trims.Select(trim => trim with { ParameterCurve = WidenTrim(trim.ParameterCurve) })],
        };
        return record with { Faces = record.Faces.SetItem(wall, wideFace), Loops = record.Loops.SetItem(loopId, wideLoop) };

        static CurveRecord WidenTrim(CurveRecord curve) => curve switch
        {
            SegmentRecord segment => new SegmentRecord(Widen(segment.Start), Widen(segment.End)),
            SplineCurveRecord spline => spline with { Controls = [.. spline.Controls.Select(Widen)] },
            _ => throw new InvalidOperationException($"Unexpected cylinder wall trim: {curve.GetType().Name}."),
        };

        static Coordinate3 Widen(Coordinate3 point) => new(point.X * ChartScale, point.Y * ChartScale, point.Z);
    }
}
