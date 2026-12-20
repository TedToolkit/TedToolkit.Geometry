// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Sheet::tensor and PreparedFace::prove in solidcore-tess/src/ray/face.rs
// and Axis::spans in solidcore-kernel/src/eval/ray_spline.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

internal sealed partial class BrepAffineRaySceneFaceSource
{
    private const int MaximumTensorSpans = 4096;

    private readonly record struct TensorSpan(int Start, double Low, double High)
    {
        internal I ToRaw(I unit) => I.Point(Low) + (I.Point(High) - I.Point(Low)) * unit;
    }

    private sealed record TensorChart(TensorControl[] Grid, int Stride, int DegreeU, int DegreeV,
        TensorSpan[] U, TensorSpan[] V);

    private static BrepRayFaceStatus ReadTensorChart(BrepRecord record, BrepFaceId id, ref ulong work,
        out TensorChart? chart)
    {
        chart = null;
        var form = ReadTensorForm(record, id, out var domain, out var projected);
        var status = form switch
        {
            HomogeneousSplineSurfaceRecord raw => ReadTensorGrid(raw.Controls, raw.KnotsU, raw.DegreeU,
                raw.KnotsV, raw.DegreeV, domain, static point => point, ref work, out chart),
            SplineSurfaceRecord { Weights.IsDefaultOrEmpty: true } raw => ReadTensorGrid(raw.Controls, raw.KnotsU,
                raw.DegreeU, raw.KnotsV, raw.DegreeV, domain, static point => new(point, 1), ref work, out chart),
            _ => BrepRayFaceStatus.Refused,
        };
        if (status == BrepRayFaceStatus.Qualified && projected is not null &&
            form is HomogeneousSplineSurfaceRecord rational && !BrepConverter.MatchesNativeProjection(rational, projected))
        {
            chart = null;
            return BrepRayFaceStatus.Refused;
        }
        return status;
    }

    private static BrepRayFaceStatus ReadTensorGrid<T>(ImmutableArray<T> controls, ImmutableArray<double> knotsU, int degreeU,
        ImmutableArray<double> knotsV, int degreeV, FaceDomainRecord domain, Func<T, HomogeneousCoordinate3> read,
        ref ulong work, out TensorChart? chart)
    {
        chart = null;
        var status = ReadTensorShape(controls, knotsU, degreeU, knotsV, degreeV, ref work);
        if (status != BrepRayFaceStatus.Qualified)
            return status;

        // Transpose the raw U-major rows once. Each ray can then copy contiguous U runs.
        var countU = knotsU.Length - degreeU - 1;
        var countV = knotsV.Length - degreeV - 1;
        var grid = new TensorGrid(new TensorControl[controls.Length], countU);
        for (var u = 0; u < countU; u++)
        for (var v = 0; v < countV; v++)
        {
            var point = read(controls[u * countV + v]);
            if (!(point.Weight > 0) || !double.IsNormal(point.Weight) || !EnclosedPoint.At(point.Numerator).IsFinite)
                return BrepRayFaceStatus.Refused;
            grid.Controls[v * countU + u] = new(EnclosedPoint.At(point.Numerator), I.Point(point.Weight));
        }

        status = ReadTensorAxes(knotsU, degreeU, knotsV, degreeV, boundsDomain: null, ref work);
        if (status != BrepRayFaceStatus.Qualified)
            return status;
        status = grid.ReadSpans(knotsU.AsSpan(), degreeU, domain.UStart, domain.UEnd, alongU: true, ref work, out var us);
        if (status != BrepRayFaceStatus.Qualified)
            return status;
        status = grid.ReadSpans(knotsV.AsSpan(), degreeV, domain.VStart, domain.VEnd, alongU: false, ref work, out var vs);
        if (status != BrepRayFaceStatus.Qualified)
            return status;
        if (us.Length * vs.Length > MaximumTensorSpans)
            return BrepRayFaceStatus.Refused;
        chart = new(grid.Controls, grid.Stride, degreeU, degreeV, us, vs);
        return BrepRayFaceStatus.Qualified;
    }

    private sealed partial class PreparedFace
    {
        private BrepRayFaceProof ProveTensor(TensorChart surface, Point3d origin, Vector3d direction, I depth,
            ref ulong work)
        {
            var width = surface.DegreeU + 1;
            var height = surface.DegreeV + 1;
            Span<TensorControl> controls = stackalloc TensorControl[width * height];
            var result = new BrepRayFaceProof(BrepRayFaceOutcome.Miss);
            var unresolved = false;
            foreach (var v in surface.V)
            foreach (var u in surface.U)
            {
                RequireWork(ref work, (ulong)controls.Length);
                for (var j = 0; j < height; j++)
                    surface.Grid.AsSpan((v.Start + j) * surface.Stride + u.Start, width).CopyTo(controls[(j * width)..]);

                var tile = TensorTile.Prove(controls, surface.DegreeU, surface.DegreeV, origin, direction, depth, ref work);
                if (tile.Outcome == BrepRayFaceOutcome.Miss)
                    continue;
                if (tile.Outcome != BrepRayFaceOutcome.Unique)
                {
                    unresolved = true;
                    continue;
                }

                var uv = new UvPoint(u.ToRaw(tile.Uv.U), v.ToRaw(tile.Uv.V));
                switch (Material(uv, origin, direction, tile.Depth, ref work))
                {
                    case true when result.Outcome == BrepRayFaceOutcome.Unique:
                        return new(BrepRayFaceOutcome.Multiple);
                    case true:
                        result = new(BrepRayFaceOutcome.Unique, tile.Depth.Scene);
                        break;
                    case null:
                        unresolved = true;
                        break;
                }
            }
            return unresolved ? default : result;
        }
    }
}
