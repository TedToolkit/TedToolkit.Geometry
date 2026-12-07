using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts form control cages without altering the control or face index order.</summary>
public static class FormCageConverter
{
    /// <summary>Copies the indexed controls and faces to the portable record.</summary>
    /// <exception cref="ArgumentNullException">The cage is null.</exception>
    public static FormCageRecord ToRecord(FormControlCage3d cage)
    {
        ArgumentNullException.ThrowIfNull(cage);
        var faces = ImmutableArray.CreateBuilder<FormCageQuadRecord>(cage.Faces.Length);
        foreach (var quad in cage.Faces)
            faces.Add(new(quad.A, quad.B, quad.C, quad.D));
        return new(Write(cage.Controls), faces.MoveToImmutable());
    }

    /// <summary>Creates a kernel control cage from the portable indices and coordinates.</summary>
    /// <exception cref="ArgumentNullException">The cage is null.</exception>
    /// <exception cref="ArgumentException">The cage exceeds its budget or contains invalid controls or indices.</exception>
    public static FormControlCage3d ToKernel(FormCageRecord cage)
    {
        ArgumentNullException.ThrowIfNull(cage);
        if (cage.Controls.IsDefault || cage.Faces.IsDefault)
            throw new ArgumentException("The cage requires both control and face arrays.", nameof(cage));
        if (cage.Controls.Length > FormControlCage3d.MaximumControls || cage.Faces.Length > FormControlCage3d.MaximumFaces)
            throw new ArgumentException("The cage exceeds the editable index budget.", nameof(cage));
        var quads = new CageQuad[cage.Faces.Length];
        for (var i = 0; i < quads.Length; i++)
        {
            var face = cage.Faces[i];
            quads[i] = new(face.A, face.B, face.C, face.D);
        }
        return new(Read(cage.Controls), quads);
    }
}
