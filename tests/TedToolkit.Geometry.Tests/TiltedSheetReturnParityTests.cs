// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::a_hooked_sheet_run_back_through_itself_is_never_passed_in_silence
// and a_self_crossing_check_that_cannot_be_made_says_so (#34728).

namespace TedToolkit.Geometry.Tests;

internal sealed class TiltedSheetReturnParityTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_measure_the_cut_on_the_common_generator_in_either_direction(bool minimum, bool interchange)
    {
        var source = BrepPrimitives.CreateSurfaceSheet(Profile(0));
        var side = new BrepEdgeId(interchange ? (minimum ? 0 : 2) : (minimum ? 3 : 1));
        var mode = CertifiedSurfaceContinuation.Tangent;
        await Assert.That(Read(4)).IsEqualTo(SheetExtensionReturnStatus.Clear);
        await Assert.That(Read(-4)).IsEqualTo(SheetExtensionReturnStatus.Crossing);
        await Assert.That(Read(-4, shear: true)).IsEqualTo(SheetExtensionReturnStatus.SelfCrossingUnchecked);
        await Assert.That(source.CheckTopology().Length).IsEqualTo(0);

        SheetExtensionReturnStatus Read(double far, bool shear = false)
        {
            var candidate = BrepPrimitives.CreateSurfaceSheet(Profile(far, shear));
            var result = new BrepSheetExtension(CertifiedSurfaceExtensionStatus.Extended, candidate);
            return source.CheckSheetExtensionReturn(side, result, mode);
        }

        BSplineSurface Profile(double far, bool shear = false)
        {
            // Place a hooked section in the plane x + y = z.
            // Rulings run from one end to the other along (-12,-12,12).
            // The crossing when y reaches -4 is the line through (4,0,4).
            var path = new List<Point2d> { new(0, 0), new(8, 0), new(4, 10), new(4, 6) };
            if (far != 0)
                path.Add(new(4, far));
            // Keep the same old parameter interval when the minimum moves.
            var clocks = Enumerable.Range(0, path.Count).Select(i => (double)i).ToArray();
            if (minimum)
            {
                path.Reverse();
                Array.Reverse(clocks);
                clocks = Array.ConvertAll(clocks, t => -t);
            }
            var poles = new List<Point3d>();
            foreach (var p in path)
            {
                poles.Add(new(p.X, p.Y, p.X + p.Y));
                poles.Add(new(p.X - 12, p.Y - 12, p.X + p.Y + 12));
            }
            if (shear)
            {
                var farEnd = minimum ? 1 : poles.Count - 1;
                poles[farEnd] = poles[farEnd] with { Z = Math.BitIncrement(poles[farEnd].Z) };
            }
            var chart = new BSplineSurface(1, 1, poles.ToArray(),
                [clocks[0], .. clocks, clocks[^1]], [0, 0, 1, 1]);
            return interchange ? chart.SwapUV() : chart;
        }
    }
}
