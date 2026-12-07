// Uses a meridian enclosure to reject obstructed rings before the local stitch.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool HasRingInsertionClearance(Brep body, BrepFaceId first, BrepFaceId second, BSplineSurface form,
        Frame3d frame, double tolerance)
    {
        var section = form.CreateIsoCurveAtU(form.DomainU.Start);
        var meridian = Bounds2d.Empty;
        foreach (var point in section.ControlPoints)
        {
            var local = frame.ToLocal(point);
            meridian = meridian.Include(new Point2d(local.X, local.Z));
        }
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            if (id == first || id == second)
                continue;
            var face = body.GetFace(id);
            var domain = face.Surface.ActiveSurfaceBounds;
            var padding = tolerance + (face.ProceduralBlend?.FormDeviationBound ?? 0);
            if (!Separate(face.Surface, domain, domain, padding, 0))
                return false;
        }
        return true;

        bool Separate(BSplineSurface source, Bounds2d domain, Bounds2d full, double padding, int depth)
        {
            var surface = domain == full ? source : source.Extract(domain);
            var box = Bounds3d.Empty;
            foreach (var point in surface.ControlPoints)
                box = box.Include(frame.ToLocal(point));
            if (box.Min.Z > meridian.Max.Y + padding || box.Max.Z < meridian.Min.Y - padding)
                return true;

            // Project the hull into the axis frame. Its radial range bounds
            // every point because the NURBS weights are positive.
            var near = box.X.Clamp(0);
            var side = box.Y.Clamp(0);
            var minimum = double.Hypot(near, side);
            var maximum = double.Hypot(box.X.MaximumMagnitude, box.Y.MaximumMagnitude);
            if (minimum > meridian.Max.X + padding || maximum < meridian.Min.X - padding)
                return true;
            if (depth == 14 ||
                minimum >= meridian.Min.X && maximum <= meridian.Max.X &&
                box.Min.Z >= meridian.Min.Y && box.Max.Z <= meridian.Max.Y)
                return false;
            if (domain.Width / full.Width >= domain.Height / full.Height)
            {
                var middle = domain.U.Evaluate(.5);
                return middle > domain.Min.X && middle < domain.Max.X &&
                    Separate(source, new(new(domain.Min.X, middle), domain.V), full, padding, depth + 1) &&
                    Separate(source, new(new(middle, domain.Max.X), domain.V), full, padding, depth + 1);
            }
            else
            {
                var middle = domain.V.Evaluate(.5);
                return middle > domain.Min.Y && middle < domain.Max.Y &&
                    Separate(source, new(domain.U, new(domain.Min.Y, middle)), full, padding, depth + 1) &&
                    Separate(source, new(domain.U, new(middle, domain.Max.Y)), full, padding, depth + 1);
            }
        }
    }
}
