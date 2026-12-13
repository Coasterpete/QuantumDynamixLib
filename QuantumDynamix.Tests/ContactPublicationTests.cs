using Microsoft.VisualStudio.TestTools.UnitTesting;
using QuantumDynamix.Physics;
using Rational = QuantumDynamix.Physics.ExactCoulombCertificate.Rational;

namespace QuantumDynamix.Tests;

[TestClass]
public sealed class ContactPublicationTests
{
    [TestMethod]
    public void PublicationDoesNotRoundTheDiameterBudgetUpOrLeakPartialComponents()
    {
        // The outward radius of 1.5 subnormal spacings is two. A rounded
        // tolerance/2 also equals two, but the reported diameter is four.
        Rational spacing = Rational.FromDouble(double.Epsilon);
        Rational radius = spacing * Rational.FromDouble(1.5);
        double[] destination = [11, 12, 13];
        Assert.IsFalse(ExactCoulombCertificate.TryPublish([default, default, default],
            destination, radius, 3 * double.Epsilon, out double refused));
        Assert.AreEqual(0, refused);
        CollectionAssert.AreEqual(new double[] { 11, 12, 13 }, destination);
        Rational halfway = Rational.FromDouble(4503599627370496) + Rational.FromDouble(.5);
        Assert.IsFalse(ExactCoulombCertificate.TryPublish([Rational.One, halfway, default],
            destination, default, 1, out _));
        CollectionAssert.AreEqual(new double[] { 11, 12, 13 }, destination);
        Assert.IsTrue(ExactCoulombCertificate.TryPublish([default, default, default],
            destination, radius, 4 * double.Epsilon, out double accepted));
        Assert.AreEqual(2 * double.Epsilon, accepted);
    }
}
