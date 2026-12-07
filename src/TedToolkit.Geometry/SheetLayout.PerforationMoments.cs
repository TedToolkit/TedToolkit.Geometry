// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the composite quadrature in SolidCore's develop/perforation.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    private struct PerforationMoments
    {
        private const int AngularPanels = 8;
        private double _volume;
        private double _faceArea;
        private double _wallArea;
        private Vector3d _first;
        private Vector3d _secondDiagonal;
        private Vector3d _secondOffDiagonal;

        internal void AddPart(PerforationPart part, PerforationZone zone, ProfileCircle hole, double centerAcross,
            double thickness, double lowAcross, double highAcross, Point3d middle)
        {
            var radius = hole.Radius;
            if (highAcross - lowAcross <= radius * 1e-12)
                return;
            var low = Math.Asin(Math.Clamp((lowAcross - centerAcross) / radius, -1, 1));
            var high = Math.Asin(Math.Clamp((highAcross - centerAcross) / radius, -1, 1));
            var step = (high - low) / AngularPanels;
            var gauss3 = GaussLegendreRule.GetNodes(3);
            var gauss8 = GaussLegendreRule.GetNodes(8);

            // The angular substitution smooths the square-root chord at the disk's extremes.
            for (var panel = 0; panel < AngularPanels; panel++)
            {
                var centroidAngle = low + step * (panel + .5);
                foreach (var sample in gauss8)
                {
                    var (sin, cos) = Math.SinCos(centroidAngle + step * .5 * sample.Location);
                    var halfChord = radius * cos;
                    var acrossPoint = hole.Center.Along(zone.Across, radius * sin);
                    var acrossWeight = sample.Weight * step * .5 * halfChord;
                    foreach (var chord in gauss3)
                    {
                        var point = acrossPoint.Along(zone.Along, halfChord * chord.Location);
                        var areaWeight = acrossWeight * chord.Weight * halfChord;
                        foreach (var depth in gauss3)
                        {
                            var (world, stretch) = part.Map(point, thickness / 2 * (1 + depth.Location));
                            Accumulate(world.OffsetFrom(middle), stretch * areaWeight * depth.Weight * thickness / 2);
                        }
                        _faceArea += part.Map(point, 0).Stretch * areaWeight;
                        _faceArea += part.Map(point, thickness).Stretch * areaWeight;
                    }
                }
            }
            AddWall(part, zone, hole, thickness, low, high);
            AddWall(part, zone, hole, thickness, Math.PI - high, Math.PI - low);
        }

        private void AddWall(PerforationPart part, PerforationZone zone, ProfileCircle hole, double thickness,
            double low, double high)
        {
            var radius = hole.Radius;
            var step = (high - low) / AngularPanels;
            var gauss = GaussLegendreRule.GetNodes(8);
            for (var panel = 0; panel < AngularPanels; panel++)
            {
                var centroidAngle = low + step * (panel + .5);
                foreach (var angle in gauss)
                {
                    var (sin, cos) = Math.SinCos(centroidAngle + step * .5 * angle.Location);
                    var point = hole.Center.Along(zone.Along, radius * cos).Along(zone.Across, radius * sin);
                    var weight = angle.Weight * step * .5 * radius;
                    foreach (var depth in gauss)
                    {
                        var arcStretch = part.Map(point, thickness / 2 * (1 + depth.Location)).Stretch * cos;
                        _wallArea += weight * double.Hypot(sin, arcStretch) * depth.Weight * thickness / 2;
                    }
                }
            }
        }

        private void Accumulate(Vector3d offset, double volume)
        {
            _volume += volume;
            _first = _first.Add(offset.Scale(volume));
            _secondDiagonal = _secondDiagonal.Add(new Vector3d(offset.X * offset.X, offset.Y * offset.Y, offset.Z * offset.Z).Scale(volume));
            _secondOffDiagonal = _secondOffDiagonal.Add(new Vector3d(offset.Y * offset.Z, offset.Z * offset.X, offset.X * offset.Y).Scale(volume));
        }

        internal readonly bool TryMeasure(Point3d middle, out SheetHoleMass mass)
        {
            mass = default;
            if (!(_volume > 0 && double.IsFinite(_volume)))
                return false;
            var shift = new Vector3d(_first.X / _volume, _first.Y / _volume, _first.Z / _volume);
            var xx = _secondDiagonal.X - _volume * shift.X * shift.X;
            var yy = _secondDiagonal.Y - _volume * shift.Y * shift.Y;
            var zz = _secondDiagonal.Z - _volume * shift.Z * shift.Z;
            mass = new(_volume, _wallArea - _faceArea, middle.Along(shift, 1), new(yy + zz, zz + xx, xx + yy),
                new(_volume * shift.Y * shift.Z - _secondOffDiagonal.X, _volume * shift.Z * shift.X - _secondOffDiagonal.Y,
                    _volume * shift.X * shift.Y - _secondOffDiagonal.Z));
            return true;
        }
    }
}
