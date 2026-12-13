package frc.robot.subsystems;

public class CRT {
    private final int[] moduli;
    private final int[] remainders;
    private final int lcm;

    public CRT(int[] moduli, int[] remainders) {
        if (moduli == null || remainders == null || moduli.length == 0
                || moduli.length != remainders.length) {
            throw new IllegalArgumentException("Expected one remainder per modulus and at least one modulus");
        }

        this.moduli = moduli.clone();
        this.remainders = remainders.clone();

        int period = 1;
        for (int modulus : this.moduli) {
            if (modulus <= 1) {
                throw new IllegalArgumentException("Every modulus must be greater than one");
            }
            if (gcd(period, modulus) != 1) {
                throw new IllegalArgumentException("CRT moduli must be pairwise coprime");
            }
            period = Math.multiplyExact(period, modulus);
        }
        lcm = period;
    }

    private static int gcd(int a, int b) {
        while (b != 0) {
            int remainder = a % b;
            a = b;
            b = remainder;
        }
        return a;
    }

    private static int modInverse(int value, int modulus) {
        int a = value;
        int b = modulus;
        int coefficient = 1;
        int nextCoefficient = 0;
        while (b != 0) {
            int quotient = a / b;
            int remainder = a % b;
            a = b;
            b = remainder;

            int updated = coefficient - quotient * nextCoefficient;
            coefficient = nextCoefficient;
            nextCoefficient = updated;
        }
        if (a != 1) {
            throw new IllegalArgumentException("Modular inverse does not exist");
        }
        return Math.floorMod(coefficient, modulus);
    }

    public int solve() {
        long answer = 0;
        for (int i = 0; i < moduli.length; i++) {
            int partialModulus = lcm / moduli[i];
            int inverse = modInverse(partialModulus, moduli[i]);
            int remainder = Math.floorMod(remainders[i], moduli[i]);
            answer = (answer + (long) partialModulus * inverse * remainder) % lcm;
        }
        return (int) answer;
    }

    public int getLcm() {
        return lcm;
    }
}
