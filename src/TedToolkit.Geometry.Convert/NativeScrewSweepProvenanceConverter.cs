// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the optional label gate in solidcore/src/surface/procedural_sweep/record.rs.

using System.Buffers.Binary;
using System.Collections.Immutable;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Record.SolidCoreNativeBrepFile;

namespace TedToolkit.Geometry.Convert;

internal static class NativeScrewSweepProvenanceConverter
{
    internal static bool IsScrew(JsonElement surface) => Kind(surface, "kind") == "sweep";

    internal static FaceRecord Complete(FaceRecord face, JsonElement native)
    {
        var form = face.Surface!;
        var authored = new SolidCoreGeometryReader().ReadNativeScrewDefinition(native);
        var net = SurfaceConverter.ReadSpline(form);
        var plain = face.ScrewSweep is null ? face : face with { ScrewSweep = null };
        if (!HasNativePointDomains(net, authored.Profile))
        {
            // Keep the existing operational import while this exchange matcher lacks native exterior-domain evaluation.
            return ReadOperationalDefinition(face, net) is { } definition && MatchesExistingOperationalSamples(net, authored, definition)
                ? face : plain;
        }
        if (!Agrees(net, authored))
            return plain;
        if (ReadOperationalDefinition(face, net) is not null)
            return face;

        return face with
        {
            ScrewSweep = null,
            NativeScrewSweepProvenance = new(native, Fingerprint(form, face.ModeledDomain)),
        };
    }

    internal static BrepFace Restore(BrepFace face, FaceRecord authored, NativeScrewSweepProvenanceRecord native)
    {
        if (authored.SurfaceLabel is not null || authored.Surface is not { } form ||
            Fingerprint(form, authored.ModeledDomain) != native.FormFingerprint)
            return face;

        try
        {
            var source = new SolidCoreGeometryReader().ReadNativeScrewDefinition(native.Surface);
            if (!HasNativePointDomains(face.NurbsForm, source.Profile) || !Agrees(face.NurbsForm, source))
                return face;
            return face.WithNativeScrewProvenance(new([.. SolidCoreTaggedBinary.Encode(native.Surface)], native.FormFingerprint));
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidDataException or InvalidOperationException or NotSupportedException)
        {
            return face;
        }
    }

    internal static NativeScrewSweepProvenanceRecord? Write(BrepFace.NativeScrewExchange? native) =>
        native is null ? null : new(SolidCoreTaggedBinary.Decode(native.Surface.AsSpan()), native.FormFingerprint);

    private static ScrewSweepNurbsForm3d? ReadOperationalDefinition(FaceRecord face, BSplineSurface net)
    {
        if (face.ScrewSweep is not { } sweep || face.ModeledDomain is not { } domain)
            return null;
        var modeled = new Bounds2d(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd);
        var probe = new BrepFace(net, [], firstSideIsReversed: false, modeledDomain: modeled);
        return ScrewSweepDefinitionConverter.Adopt(probe, sweep).ScrewSweepDefinition?.ScrewDefinition;
    }

    private static bool MatchesExistingOperationalSamples(BSplineSurface net, SolidCoreGeometryReader.NativeScrewDefinition authored,
        ScrewSweepNurbsForm3d definition)
    {
        try
        {
            var (a, b, swapped) = (authored.Shift, authored.Scale, authored.Swapped);
            var natural = net.ActiveSurfaceBounds;
            var stations = definition.Stations;
            foreach (var uv in SampleSites(natural, natural.Midpoint))
            {
                var profile = a.X + b.X * (swapped ? uv.Y : uv.X);
                var station = a.Y + b.Y * (swapped ? uv.X : uv.Y);
                var cached = net.Evaluate(uv.X, uv.Y);
                var defined = definition.Evaluate(Math.Clamp(station, stations[0], stations[^1]), profile);
                if (!WithinClaim(cached, defined, authored.Sweep.FormDeviationBound))
                    return false;
            }
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool Agrees(BSplineSurface net, SolidCoreGeometryReader.NativeScrewDefinition authored)
    {
        try
        {
            var profile = CurveConverter.ToKernel(authored.Profile);
            var sweep = authored.Sweep;
            var (origin, rawAxis) = (CoordinateConversion.Read(sweep.Origin), CoordinateConversion.ReadVector(sweep.Axis));
            var radial = default(Vector3d);
            if (!rawAxis.TryNormalizeDirection(out var axis) ||
                sweep.RadialDirection is { } direction && !CoordinateConversion.ReadVector(direction).TryNormalizeDirection(out radial))
                return false;

            var (a, b, swapped) = (authored.Shift, authored.Scale, authored.Swapped);
            var domain = net.ActiveSurfaceBounds;
            var middle = new Point2d(.5 * (domain.Min.X + domain.Max.X), .5 * (domain.Min.Y + domain.Max.Y));
            foreach (var uv in SampleSites(domain, middle))
            {
                var w = a.X + b.X * (swapped ? uv.Y : uv.X);
                var t = a.Y + b.Y * (swapped ? uv.X : uv.Y);
                if (!double.IsFinite(w) || !double.IsFinite(t))
                    return false;

                // The native derivative-zero profile path clamps out-of-bounds parameters and chooses the left span.
                var profilePoint = profile.Evaluate(Math.Clamp(w, profile.DomainStart, profile.DomainEnd), SplineKnotSide.Left);
                var angle = TurnAt(sweep.Stations, sweep.HalfAngles, t);
                var (sin, cos) = Math.SinCos(angle);
                var arm = profilePoint.OffsetFrom(origin).Add(radial.Scale(RadialOffset(sweep.RadialOffsets, angle)));
                var turned = arm.Scale(cos).Add(axis.Cross(arm).Scale(sin)).Add(axis.Scale(axis.Dot(arm) * (1 - cos)));
                var defined = origin.Along(turned.Add(axis.Scale(sweep.Pitch * angle / Math.Tau)), 1);
                var cached = net.EvaluateDerivatives(uv.X, uv.Y, 0, Span<Vector3d>.Empty, SplineKnotSide.Left, SplineKnotSide.Left);
                if (!WithinClaim(cached, defined, sweep.FormDeviationBound))
                    return false;
            }
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidDataException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool HasNativePointDomains(BSplineSurface net, CurveRecord profile)
    {
        var (knots, degree, controls) = profile switch
        {
            SplineCurveRecord spline => (spline.Knots, spline.Degree, spline.Controls.Length),
            HomogeneousSplineCurveRecord spline => (spline.Knots, spline.Degree, spline.Controls.Length),
            _ => throw new InvalidOperationException("A native screw label must use a spline profile."),
        };
        // Native natural bounds include exterior knots. Use the managed evaluator only when these are its active bounds.
        return net.KnotsU[0] == net.DomainU.Start && net.KnotsU[^1] == net.DomainU.End &&
            net.KnotsV[0] == net.DomainV.Start && net.KnotsV[^1] == net.DomainV.End &&
            knots[0] == knots[degree] && knots[^1] == knots[controls];
    }

    private static Point2d[] SampleSites(Bounds2d domain, Point2d middle) =>
        [domain.Min, new(domain.Max.X, domain.Min.Y), new(domain.Min.X, domain.Max.Y), domain.Max, middle];

    private static bool WithinClaim(Point3d cached, Point3d defined, double claim) =>
        cached.OffsetFrom(defined).Length <= claim + 1e-12 * (1 + cached.MaximumMagnitude);

    private static double RadialOffset(ImmutableArray<ScrewSweepOffsetRecord> offsets, double angle)
    {
        if (offsets.IsDefaultOrEmpty)
            return 0;
        if (angle <= offsets[0].Angle)
            return offsets[0].Offset;
        for (var i = 1; i < offsets.Length; i++)
        {
            var to = offsets[i];
            if (angle > to.Angle)
                continue;
            var from = offsets[i - 1];
            return from.Offset + (to.Offset - from.Offset) * (angle - from.Angle) / (to.Angle - from.Angle);
        }
        return offsets[^1].Offset;
    }

    private static double TurnAt(ImmutableArray<double> stations, ImmutableArray<double> halves, double parameter)
    {
        // Native checked labels permit station widths independent of the authored half angles.
        var t = Math.Clamp(parameter, stations[0], stations[^1]);
        var found = stations.BinarySearch(t);
        var span = Math.Min(found >= 0 ? found : ~found - 1, halves.Length - 1);
        var start = stations[span];
        var end = stations[span + 1];
        var fraction = 2 * (t - start) / (end - start) - 1;
        return .5 * (start + end) + 2 * Math.Atan(Math.Tan(.5 * halves[span]) * fraction);
    }

    private static string Fingerprint(SplineSurfaceRecord form, FaceDomainRecord? chart)
    {
        using var hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
        hash.AppendData("SolidCoreScrewFace/1"u8);
        var word = new byte[sizeof(long)];
        Add(form.DegreeU);
        Add(form.DegreeV);
        AddNumbers(form.KnotsU);
        AddNumbers(form.KnotsV);
        Add(form.Controls.Length);
        foreach (var point in form.Controls)
        {
            AddNumber(point.X);
            AddNumber(point.Y);
            AddNumber(point.Z);
        }
        AddNumbers(form.Weights);
        Add(chart.HasValue ? 1 : 0);
        if (chart is { } domain)
        {
            AddNumber(domain.UStart);
            AddNumber(domain.UEnd);
            AddNumber(domain.VStart);
            AddNumber(domain.VEnd);
        }
        return System.Convert.ToHexString(hash.GetHashAndReset());

        void Add(long value)
        {
            BinaryPrimitives.WriteInt64LittleEndian(word, value);
            hash.AppendData(word);
        }

        void AddNumber(double value) => Add(BitConverter.DoubleToInt64Bits(value));

        void AddNumbers(ImmutableArray<double> values)
        {
            Add(values.IsDefault ? 0 : values.Length);
            if (!values.IsDefault)
                foreach (var value in values)
                    AddNumber(value);
        }
    }
}
