fn main() {
    let input = r#"
let std = open stdlib

let Pub = publish "onshape" "https://cad.onshape.com/documents/bf473cab49b9594259a1a5ae/w/605c91602416257de10e6a64/e/8e8c46c77012ef34ffd2b4d8"
let PubPiston = publish "onshape" "https://cad.onshape.com/documents/bf473cab49b9594259a1a5ae/w/605c91602416257de10e6a64/e/17c16d71a8a15734e8341ab6"

let getSkel = fun atPos footPitch footRoll kneePitch ->
    module ->
        // foot
        let footOrigin = atPos

        // Pitch roll origin
        compose (tz 0.08) footOrigin; dup

        // Calf piston arrival
        compose (ay 20.0 + tx -0.05) .; dup
        let calfPistonArrival = compose (ty 0.02) .
        let calfPistonArrivalRight = compose (ty -0.02) .

        // Pitch roll
        let pitchRollOrigin = compose (ax footRoll) .

        // calf origin
        let calfOrigin = compose (tz 0.02 + ay footPitch) pitchRollOrigin

        // Knee origin
        let knee = compose (ay 10.0 + tz 0.5) calfOrigin

        // Calf piston start
        compose (ay 10.0 + tz -0.1) knee; dup; dup
        let pistonRef = compose (ty 0.02) .
        let tibiaPistonOrigin = std.twoAxisGimbal pistonRef
        let tibiaPistonRodOrigin = collapse calfPistonArrival (std.freeZAxis tibiaPistonOrigin)
        let tibiaPistonLength = magnitude (difference tibiaPistonOrigin tibiaPistonRodOrigin)

        let tibiaPistonOriginRight = std.twoAxisGimbal (compose (ty -0.02) .)
        let tibiaPistonRodOriginRight = collapse calfPistonArrivalRight (std.freeZAxis tibiaPistonOriginRight)
        let tibiaPistonLengthRight = magnitude (difference tibiaPistonOriginRight calfPistonArrivalRight)

        let pistonOrigin = compose (tz tibiaPistonLength) origin

        // patella tibia attach point
        let patellaAttachPoint = compose (ay 40.0 + tx 0.08) knee

        // patella transfer origin
        compose (ay kneePitch + ay -10.0 + tz 0.05) knee
        let transferOrigin = compose (ay (free)) .

        // patella origin TODO:
        compose (tx 0.1) transferOrigin;
        let patellaOrigin = compose (ay (free)) .
        collapse patellaAttachPoint (compose (tz -0.12) patellaOrigin)

        // thigh origin
        let thighOrigin = compose (ay kneePitch + ay -20.0 + tz 0.5) knee

        // Thigh piston
        compose (tz -0.1 + tx 0.08) thighOrigin;
        let thighPistonOrigin = compose (ay (free)) .
        collapse patellaOrigin (compose (tz (free)) thighPistonOrigin)
        let thighPistonLength = magnitude (difference thighPistonOrigin .)
    "#;

    println!("Parsing DSL input...\n");
    
    match pointer_mk14::dsl_parser::parse(input) {
        Ok(module) => {
            println!("✓ Parse successful!\n");
            println!("AST:\n");
            println!("{}", module);
        }
        Err(errors) => {
            println!("✗ Parse errors:\n");
            for error in errors {
                println!("  Error at position {}: {}", error.position, error.message);
            }
        }
    }
}

