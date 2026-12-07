// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts graph_g1_curved in SolidCore's blend/blend_setback/curved.rs.

namespace TedToolkit.Geometry;

internal static class SetbackCurvedGraph
{
    internal static SetbackFill? Create(SetbackCurvedBoundary boundary, double tolerance, bool requireMargin = false) =>
        Create(boundary, tolerance, out _, requireMargin);

    internal static SetbackFill? Create(SetbackCurvedBoundary boundary, double tolerance, out bool uncertified, bool requireMargin = false)
    {
        uncertified = false;
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var origin = boundary.Origin.OffsetFrom(default);
        var rounding = new SetbackCurvedRounding(boundary.RoundingFactor, origin.Length, requireMargin);
        var count = boundary.Rounds.Length;
        for (var degree = 3; degree <= 9; degree++)
        {
            var model = SetbackCurvedGraphModel.Create(boundary, degree);
            if (model is null)
                continue;
            var scale = model.HeightTargets.Max(value => Math.Abs(value));
            var affine = SetbackAffineSystem.Solve(model.HeightEqualities, model.HeightTargets, 1e-9 * (1 + scale));
            if (affine is null || affine.FreeDirections.RowCount == 0)
                continue;
            var rows = CreateRows(model, affine, boundary.Axis, rounding with { Margin = false });
            if (rows is null)
                return null;

            var (hessian, linear) = SetbackBendingEnergy.ReadQuadratic(model.Patches, affine, boundary.Axis, includeControlNet: true);
            var solved = SetbackQuadraticProgram.Solve(hessian, linear, rows, 1e-13, accountForRounding: true, out _);
            if (solved.Solution is not { } solution)
                continue;
            var variables = affine.Evaluate(solution);
            var nets = Array.ConvertAll(model.Patches, patch => patch.Evaluate(variables, boundary.Axis));
            if (Certify(nets, model.CurvatureBounds))
                return new(degree, Array.ConvertAll(nets, ToWorld));
        }
        uncertified = true;
        return null;

        bool Certify(SetbackBezierNet[] nets, double[] minima)
        {
            for (var i = 0; i < nets.Length; i++)
            {
                var first = i < count ? boundary.LocalFaces[boundary.Cycle[i].FaceIndex] : null;
                var second = i < count ? boundary.LocalFaces[boundary.Cycle[(i + 1) % count].FaceIndex] : null;
                if (!SetbackCurvedCurvature.CertifyGraphPatch(nets[i], boundary.Axis, minima[i], rounding, first, second) ||
                    !SetbackCurvedControlNet.Certify(nets[i], boundary.LocalFaces, boundary.Convex, tolerance, rounding))
                    return false;
            }
            return true;
        }

        BSplineSurface ToWorld(SetbackBezierNet net)
        {
            var controls = net.Controls.ToArray();
            for (var i = 0; i < controls.Length; i++)
                controls[i] = new(controls[i].Numerator.Add(origin.Scale(controls[i].Weight)), controls[i].Weight);
            return new SetbackBezierNet(net.DegreeU, net.DegreeV, controls).ToSurface();
        }
    }

    private static SetbackSectorRows? CreateRows(SetbackCurvedGraphModel model, SetbackAffineSystem affine, Vector3d axis,
        SetbackCurvedRounding rounding)
    {
        var patches = new SetbackSectorPatch[model.Patches.Length];
        for (var i = 0; i < patches.Length; i++)
        {
            var patch = model.Patches[i];
            var curvature = SetbackCurvedCurvature.ReadGraphCurvature(patch, axis, model.CurvatureBounds[i]);
            var side = rounding.ReadOrientation(curvature.Base.Orientation);
            if (side == 0)
                return null;
            var indices = Array.ConvertAll(patch.Heights, height => height.Variable);
            var pieces = SetbackSectorConstraints.Prepare(indices, [curvature.Base.L, curvature.Base.M, curvature.Base.N],
                curvature.HeightTerms, model.SingularAngles[i], affine.Particular, affine.FreeDirections);
            patches[i] = new(pieces, side, rounding.Slack(pieces.Scale));
        }
        return SetbackSectorRows.Create(affine.FreeDirections.RowCount, patches);
    }
}
