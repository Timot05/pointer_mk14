fn main() {
    // Simple test cases to verify parser works
    let test_cases = vec![
        ("Simple let binding", "let x = 42"),
        ("Let with identifier", "let y = x"),
        ("Expression statement", "x"),
        ("Number literal", "123"),
        ("String literal", r#""hello""#),
        ("Stack operations", "dup drop swap rotate"),
        ("Binary operation", "x + y"),
        ("Function application", "f x y"),
        ("Dot access", "obj.field"),
        ("Stack top", "."),
        ("Parentheses", "(x + y)"),
        ("Multiple statements", "let a = 1\nlet b = 2\nlet c = a + b"),
        ("Multiline with top-level expression", "let footOrigin = origin\nlet prev = tx 0.1 footOrigin\ntz 0.2 prev"),
    ];

    for (name, input) in test_cases {
        println!("Testing: {}\nInput: {}\n", name, input);
        
        match pointer_mk14::dsl_parser::parse(input) {
            Ok(program) => {
                println!("✓ Parse successful! ({} items)\n", program.items.len());
                for (i, item) in program.items.iter().enumerate() {
                    println!("  Item {}: {:?}", i, item);
                }
            }
            Err(errors) => {
                println!("✗ Parse errors:\n");
                for error in errors {
                    println!("  Error at position {}: {}", error.position, error.message);
                }
            }
        }
        println!("{}\n", "=".repeat(50));
    }
}

