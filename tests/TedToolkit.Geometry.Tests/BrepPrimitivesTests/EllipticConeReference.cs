namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal static class EllipticConeReference
{
    internal static async Task Check(IReadOnlyDictionary<string, double[]> native)
    {
        var frame = Frame3d.Identity;
        var lowerTilt = new Vector2d(12, 10);
        var upperTilt = new Vector2d(16, -7);
        await CheckBody(frame, 2, true, "elliptic-caps");
        await CheckBody(frame, 3, false, "elliptic-open");
        await CheckBody(frame, 0, false, "elliptic-open-apex");
        await CheckBody(PlanarBrepReference.Oblique, 2, true, "elliptic-oblique");
        await Assert.That(native["elliptic-apex-status"].SequenceEqual([1001, 0])).IsTrue();
        Action cappedApex = () => _ = BrepPrimitives.CreateConeWithEllipticEnds(frame, 3, 0, 6, lowerTilt, upperTilt);
        await Assert.That(cappedApex).Throws<ArgumentOutOfRangeException>();

        async Task CheckBody(Frame3d placement, double topRadius, bool capped, string key)
        {
            await Assert.That(native[key + "-status"].SequenceEqual([1000, 1])).IsTrue().Because(key);
            var body = BrepPrimitives.CreateConeWithEllipticEnds(placement, 3, topRadius, 6, lowerTilt, upperTilt, capped);
            await SolidBrepReference.CheckTopology(body, native, key, (face, trace, label) =>
                face.Surface.DegreeU == 1 && face.Surface.DegreeV == 1
                    ? AngularSolidReference.CheckPlane(face.Surface, trace, label)
                    : PlanarBrepReference.CheckSurface(face.Surface, trace, label), manifold: capped);
            await AngularSolidReference.CheckTrimLoops(body, topRadius == 0 ? 2 : 0, key);
            if (capped)
                await CheckMass(body, placement, native[key + "-mass"], key);
            else
                await Assert.That(native[key + "-mass"].SequenceEqual([0, 0])).IsTrue().Because(key);
        }
    }

    private static async Task CheckMass(Brep body, Frame3d reference, double[] native, string key)
    {
        var area = 0d;
        var volume = 0d;
        foreach (var side in body.Shells[0].Faces.ToArray())
        {
            var surface = body.GetFace(side.Face).Surface;
            if (surface.DegreeU != 1 || surface.DegreeV != 1)
            {
                var wall = SolidBrepReference.IntegrateSupport(surface, reference);
                area += wall.Area;
                volume += side.IsReversed ? -wall.Volume : wall.Volume;
                continue;
            }

            var (point, du, dv) = surface.EvaluateWithDerivatives(surface.DomainU.Start, surface.DomainV.Start);
            var hasFrame = Frame3d.TryCreate(reference.Origin, du, dv, out var capFrame);
            await Assert.That(hasFrame).IsTrue().Because(key);
            var cap = SolidBrepReference.MeasureBoundary(body, side, capFrame);
            area += Math.Abs(cap.Area);
            volume += cap.Area * capFrame.ToLocal(point).Z / 3;
        }
        await SolidBrepReference.CheckMass(native, area, volume, key);
    }
}
