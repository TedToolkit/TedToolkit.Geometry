namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CreatePipeSweepTests
{
    private static async Task CheckSupport(BrepFace face, double[] records, BSplineCurve trajectory, double radius, string key)
    {
        if (face.Surface.IsPlanar())
        {
            await SweepBrepReference.CheckSupport(face, records, key);
            return;
        }

        var surface = face.Surface;
        for (var i = 0; i < 5; i++)
        {
            var point = PlanarBrepReference.ReadPoint(records, 4 + i * 3);
            var solution = trajectory.DropPoint(point).Solution;
            await Assert.That(solution.HasValue).IsTrue().Because(key);
            await Assert.That(Math.Abs(solution.GetValueOrDefault().Distance - radius)).IsLessThanOrEqualTo(.008).Because(key);
        }

        var u = surface.DomainU;
        var v = surface.DomainV;
        foreach (var fraction in new[] { 0d, .19, .46, .83, 1d })
            foreach (var angle in new[] { 0d, .12, .41, .76 })
            {
                var point = surface.Evaluate(double.Lerp(u.Start, u.End, fraction), double.Lerp(v.Start, v.End, angle));
                var solution = trajectory.DropPoint(point).Solution;
                await Assert.That(solution.HasValue).IsTrue().Because(key);
                await Assert.That(Math.Abs(solution.GetValueOrDefault().Distance - radius)).IsLessThanOrEqualTo(.008).Because(key);
            }
    }
}
