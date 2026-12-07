// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_FitSrfInterpBicubic and N_FitPtsNormals in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Specifies how bicubic grid interpolation estimates tangent directions.</summary>
public enum SurfaceBicubicTangentEstimation
{
    /// <summary>Weights neighboring chords by their change in direction.</summary>
    Akima,

    /// <summary>Uses the derivative of a local quadratic through neighboring sites.</summary>
    Bessel,
}

public sealed partial class BSplineSurface
{
    /// <summary>Interpolates a rectangular grid using cubic Hermite patches in both directions.</summary>
    /// <param name="points">Finite samples stored with V varying fastest.</param>
    /// <param name="countU">The number of U sample sites, at least three.</param>
    /// <param name="countV">The number of V sample sites, at least three.</param>
    /// <param name="tangentEstimation">The rule used to estimate tangent directions at the sites.</param>
    /// <param name="normals">Optional finite, nonzero normals in the same order as the samples.</param>
    /// <returns>A clamped polynomial bicubic spline on the unit square, with double knots at the interior sites.</returns>
    /// <remarks>
    /// Each parameter interval is proportional to the sum of its chords across the grid.
    /// When given normals, the fit constrains the adjacent controls to each sample's tangent plane.
    /// </remarks>
    /// <exception cref="ArgumentException">The grid, normals, or tangent estimation rule are invalid.</exception>
    /// <exception cref="ArithmeticException">The grid cannot define distinct sites, nonzero tangents, or finite controls.</exception>
    public static BSplineSurface InterpolateBicubicGrid(ReadOnlySpan<Point3d> points, int countU, int countV,
        SurfaceBicubicTangentEstimation tangentEstimation = SurfaceBicubicTangentEstimation.Akima,
        ReadOnlySpan<Vector3d> normals = default)
    {
        if (countU < 3 || countV < 3 || (long)countU * countV != points.Length || 4L * points.Length > Array.MaxLength)
            throw new ArgumentException("The samples must form the specified rectangular grid with at least three sites on each axis.", nameof(points));
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("The sample points must be finite.", nameof(points));
        if (tangentEstimation is not (SurfaceBicubicTangentEstimation.Akima or SurfaceBicubicTangentEstimation.Bessel))
            throw new ArgumentOutOfRangeException(nameof(tangentEstimation));
        if (!normals.IsEmpty && normals.Length != points.Length)
            throw new ArgumentException("Provide one normal per sample.", nameof(normals));
        var unitNormals = new Vector3d[normals.Length];
        for (var i = 0; i < normals.Length; i++)
            if (!normals[i].TryNormalizeDirection(out unitNormals[i]))
                throw new ArgumentException("The sample normals must be finite and nonzero.", nameof(normals));

        var u = new BicubicAxis(points, countU, countV, countV, 1, tangentEstimation);
        var v = new BicubicAxis(points, countV, countU, 1, countV, tangentEstimation);
        var controlCountV = 2 * countV;
        var controls = new Point3d[4 * points.Length];
        for (var i = 0; i < countU; i++)
        {
            var uStencil = u.Stencils[i];
            for (var j = 0; j < countV; j++)
            {
                var vStencil = v.Stencils[j];
                // Differentiate each scaled tangent in the other direction, then blend the two mixed partials.
                var duvFromV = uStencil.Differentiate(v.Tangents, j, i + 1);
                var duvFromU = vStencil.Differentiate(u.Tangents, i, j + 1);
                var blend = uStencil.Next / (uStencil.Next + vStencil.Next);
                var twist = duvFromV.Scale(1 - blend).Add(duvFromU.Scale(blend));
                var site = i * countV + j;
                var point = points[site];
                var tangentU = u.Tangents[i, j + 1];
                var tangentV = v.Tangents[j, i + 1];
                // Retain the two adjacent Bézier controls per axis and the end control at each corner.
                for (var a = 0; a < 2; a++)
                {
                    var stepU = u.ControlSteps[2 * i + a];
                    var edgeU = point.Along(tangentU, stepU);
                    for (var b = 0; b < 2; b++)
                    {
                        var stepV = v.ControlSteps[2 * j + b];
                        var control = edgeU.Along(tangentV, stepV);
                        if (stepU != 0 && stepV != 0)
                            control = control.Along(twist, stepU * stepV);
                        if (unitNormals.Length != 0 && (stepU != 0 || stepV != 0))
                        {
                            var normal = unitNormals[site];
                            control = control.Along(normal, -control.OffsetFrom(point).Dot(normal));
                        }
                        if (!control.IsFinite)
                            throw new ArithmeticException("The bicubic interpolation controls cannot be represented.");
                        controls[(2 * i + a) * controlCountV + 2 * j + b] = control;
                    }
                }
            }
        }
        return new BSplineSurface(3, 3, controls, u.Knots, v.Knots);
    }

    private readonly record struct BicubicStencil(double Previous, double Next)
    {
        internal Vector3d Differentiate(Vector3d[,] tangents, int along, int across)
        {
            var center = tangents[along, across];
            return center.Subtract(tangents[along, across - 1]).Scale(Previous)
                .Add(tangents[along, across + 1].Subtract(center).Scale(Next));
        }
    }

    private sealed class BicubicAxis
    {
        internal readonly double[] Knots;
        internal readonly double[] ControlSteps;
        internal readonly BicubicStencil[] Stencils;
        internal readonly Vector3d[,] Tangents;

        internal BicubicAxis(ReadOnlySpan<Point3d> points, int siteCount, int lineCount, int siteStride, int lineStride,
            SurfaceBicubicTangentEstimation tangentEstimation)
        {
            var parameters = new double[siteCount + 2];
            var lineLengths = new double[lineCount];
            var chords = new Vector3d[lineCount, siteCount + 3];
            var totalLength = 0d;
            var closed = true;
            for (var line = 0; line < lineCount; line++)
            {
                var start = line * lineStride;
                var end = start + (siteCount - 1) * siteStride;
                closed &= points[end].OffsetFrom(points[start]).Length <= 1e-7;
                for (var i = 1; i < siteCount; i++)
                {
                    var chord = points[start + i * siteStride].OffsetFrom(points[start + (i - 1) * siteStride]);
                    chords[line, i + 1] = chord;
                    var length = chord.Length;
                    parameters[i + 1] += length;
                    lineLengths[line] += length;
                }
                totalLength += lineLengths[line];
            }
            if (!(totalLength > 0 && double.IsFinite(totalLength)))
                throw new ArithmeticException("The sample grid does not define finite chord lengths.");
            for (var i = 2; i < siteCount; i++)
                parameters[i] = parameters[i - 1] + parameters[i] / totalLength;
            parameters[0] = -parameters[2];
            parameters[siteCount] = 1;
            parameters[^1] = 2 - parameters[siteCount - 1];

            Knots = new double[2 * siteCount + 4];
            Knots.AsSpan(2 * siteCount).Fill(1);
            ControlSteps = new double[2 * siteCount];
            Stencils = new BicubicStencil[siteCount];
            for (var i = 0; i < siteCount; i++)
            {
                var previous = parameters[i + 1] - parameters[i];
                var next = parameters[i + 2] - parameters[i + 1];
                if (!(previous > 0 && next > 0))
                    throw new ArithmeticException("The sample grid does not define distinct parameter sites.");
                var fraction = previous / (previous + next);
                Stencils[i] = new((1 - fraction) / previous, fraction / next);
                if (i > 0)
                    ControlSteps[2 * i] = -previous / 3;
                if (i < siteCount - 1)
                    ControlSteps[2 * i + 1] = next / 3;
                if (i > 0 && i < siteCount - 1)
                    Knots[2 * i + 2] = Knots[2 * i + 3] = parameters[i + 1];
            }

            Tangents = new Vector3d[siteCount, lineCount + 2];
            for (var line = 0; line < lineCount; line++)
            {
                ExtendChords(chords, line, siteCount, closed);
                for (var i = 0; i < siteCount; i++)
                {
                    var before = chords[line, i + 1];
                    var after = chords[line, i + 2];
                    var stencil = Stencils[i];
                    if (tangentEstimation == SurfaceBicubicTangentEstimation.Akima)
                    {
                        var left = chords[line, i].Cross(before).Length;
                        var right = after.Cross(chords[line, i + 3]).Length;
                        var area = left + right;
                        if (!double.IsFinite(area))
                            throw new ArithmeticException("The Akima chord weights cannot be represented.");
                        var fraction = area > 1e-9 ? left / area : .5;
                        stencil = new(1 - fraction, fraction);
                    }
                    var tangent = before.Scale(stencil.Previous).Add(after.Scale(stencil.Next));
                    if (!tangent.TryNormalizeDirection(out var unit) &&
                        !(i == 0 && after.TryNormalizeDirection(out unit)) &&
                        !(i == siteCount - 1 && before.TryNormalizeDirection(out unit)))
                        throw new ArithmeticException("The sample grid does not define a tangent at every site.");
                    Tangents[i, line + 1] = unit.Scale(lineLengths[line]);
                }
            }

            for (var i = 0; i < siteCount; i++)
            {
                Tangents[i, 0] = Tangents[i, 1].Scale(2).Subtract(Tangents[i, 2]);
                Tangents[i, lineCount + 1] = Tangents[i, lineCount].Scale(2).Subtract(Tangents[i, lineCount - 1]);
            }
        }

        private static void ExtendChords(Vector3d[,] chords, int line, int count, bool closed)
        {
            if (closed)
            {
                chords[line, 0] = chords[line, count - 1];
                chords[line, 1] = chords[line, count];
                chords[line, count + 1] = chords[line, 2];
                chords[line, count + 2] = chords[line, 3];
                return;
            }
            chords[line, 1] = chords[line, 2].Scale(2).Subtract(chords[line, 3]);
            chords[line, 0] = chords[line, 1].Scale(2).Subtract(chords[line, 2]);
            chords[line, count + 1] = chords[line, count].Scale(2).Subtract(chords[line, count - 1]);
            chords[line, count + 2] = chords[line, count + 1].Scale(2).Subtract(chords[line, count]);
        }
    }
}
