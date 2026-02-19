use logos::Logos;

#[derive(Logos, Debug, PartialEq, Clone)]
#[logos(skip r"[ \t\f]+")] // Skip horizontal whitespace (spaces, tabs, form-feed)
#[logos(skip r"\r")] // Skip CR by itself
#[logos(skip r"//[^\n]*")] // Skip single-line comments (stops at newline, which we'll tokenize)
#[logos(skip r"/\*([^*]|\*[^/])*\*/")] // Skip multi-line comments
pub enum Token {
    // Newline token - matches one or more newlines as a single token
    #[regex(r"\n+")]
    Newline,
    // Keywords
    #[token("let")]
    Let,
    #[token("open")]
    Open,
    #[token("publish")]
    Publish,
    #[token("fun")]
    Fun,
    #[token("module")]
    Module,
    #[token("dup")]
    Dup,
    #[token("pop")]
    Pop,
    // "drop" is now a builtin function (list drop), not a stack keyword
    #[token("swap")]
    Swap,
    #[token("rotate")]
    Rotate,
    #[token("end")]
    End,

    // Operators
    #[token("->")]
    Arrow,
    #[token("+")]
    Plus,
    #[token("-")]
    Minus,
    #[token(".")]
    Dot,
    #[token("=")]
    Equals,
    #[token(";")]
    Semicolon,
    #[token(",")]
    Comma,
    // ?2.4 — unknown with initial value
    #[regex(r"\?-?[0-9]+\.[0-9]+([eE][+-]?[0-9]+)?", |lex| lex.slice()[1..].parse().ok())]
    #[regex(r"\?-?[0-9]+\.[0-9]*", |lex| lex.slice()[1..].parse().ok())]
    #[regex(r"\?-?\.[0-9]+([eE][+-]?[0-9]+)?", |lex| lex.slice()[1..].parse().ok())]
    #[regex(r"\?-?[0-9]+", |lex| lex.slice()[1..].parse::<f64>().ok())]
    QuestionVal(f64),

    #[token("?")]
    Question,

    // !3.3 — free with initial value
    #[regex(r"!-?[0-9]+\.[0-9]+([eE][+-]?[0-9]+)?", |lex| lex.slice()[1..].parse().ok())]
    #[regex(r"!-?[0-9]+\.[0-9]*", |lex| lex.slice()[1..].parse().ok())]
    #[regex(r"!-?\.[0-9]+([eE][+-]?[0-9]+)?", |lex| lex.slice()[1..].parse().ok())]
    #[regex(r"!-?[0-9]+", |lex| lex.slice()[1..].parse::<f64>().ok())]
    BangVal(f64),

    #[token("!")]
    Bang,
    #[token("*")]
    Star,
    #[token("/")]
    Slash,
    #[token("|>")]
    Pipe,
    #[token(">>")]
    Compose,

    // Identifiers (must come after keywords to avoid conflicts)
    #[regex(r"[a-zA-Z_][a-zA-Z0-9_]*", |lex| lex.slice().to_string())]
    Identifier(String),

    // Numbers
    #[regex(r"-?[0-9]+\.[0-9]+([eE][+-]?[0-9]+)?", |lex| lex.slice().parse().ok())]
    #[regex(r"-?[0-9]+\.[0-9]*", |lex| lex.slice().parse().ok())]
    #[regex(r"-?\.[0-9]+([eE][+-]?[0-9]+)?", |lex| lex.slice().parse().ok())]
    Float(f64),
    
    #[regex(r"-?[0-9]+", |lex| lex.slice().parse().ok())]
    Integer(i64),

    // String literals
    #[regex(r#""([^"\\]|\\.)*""#, |lex| {
        let slice = lex.slice();
        // Remove surrounding quotes and unescape
        let inner = &slice[1..slice.len()-1];
        inner.replace("\\\"", "\"").replace("\\\\", "\\").to_string()
    })]
    String(String),

    // Punctuation
    #[token("(")]
    LeftParen,
    #[token(")")]
    RightParen,
    #[token("{")]
    LeftBrace,
    #[token("}")]
    RightBrace,
    #[token("[")]
    LeftBracket,
    #[token("]")]
    RightBracket,
}

#[cfg(test)]
mod tests {
    use super::Token;
    use logos::Logos;

    fn tokenize(input: &str) -> Vec<Token> {
        Token::lexer(input)
            .filter_map(|result| result.ok())
            .collect()
    }

    #[test]
    fn test_keywords() {
        let tokens = tokenize("let open publish fun module pop");
        assert_eq!(
            tokens,
            vec![
                Token::Let,
                Token::Open,
                Token::Publish,
                Token::Fun,
                Token::Module,
                Token::Pop,
            ]
        );
    }

    #[test]
    fn test_operators() {
        let tokens = tokenize("-> + - . = ; ,");
        assert_eq!(
            tokens,
            vec![
                Token::Arrow,
                Token::Plus,
                Token::Minus,
                Token::Dot,
                Token::Equals,
                Token::Semicolon,
                Token::Comma,
            ]
        );
    }

    #[test]
    fn test_identifiers() {
        let tokens = tokenize("foo bar_123 _baz");
        assert_eq!(
            tokens,
            vec![
                Token::Identifier("foo".to_string()),
                Token::Identifier("bar_123".to_string()),
                Token::Identifier("_baz".to_string()),
            ]
        );
    }

    #[test]
    fn test_numbers() {
        let tokens = tokenize("123 45.67 -10 0.5 -3.14");
        assert_eq!(
            tokens,
            vec![
                Token::Integer(123),
                Token::Float(45.67),
                Token::Integer(-10),
                Token::Float(0.5),
                Token::Float(-3.14),
            ]
        );
    }

    #[test]
    fn test_strings() {
        let tokens = tokenize(r#""hello" "world with spaces" "escaped\"quote""#);
        assert_eq!(
            tokens,
            vec![
                Token::String("hello".to_string()),
                Token::String("world with spaces".to_string()),
                Token::String("escaped\"quote".to_string()),
            ]
        );
    }

    #[test]
    fn test_punctuation() {
        let tokens = tokenize("() {} []");
        assert_eq!(
            tokens,
            vec![
                Token::LeftParen,
                Token::RightParen,
                Token::LeftBrace,
                Token::RightBrace,
                Token::LeftBracket,
                Token::RightBracket,
            ]
        );
    }

    #[test]
    fn test_list_and_tuple_tokens() {
        let tokens = tokenize("[1 2] (3, 4)");
        assert_eq!(
            tokens,
            vec![
                Token::LeftBracket,
                Token::Integer(1),
                Token::Integer(2),
                Token::RightBracket,
                Token::LeftParen,
                Token::Integer(3),
                Token::Comma,
                Token::Integer(4),
                Token::RightParen,
            ]
        );
    }

    #[test]
    fn test_whitespace_skipped() {
        let tokens = tokenize("let   \t\n  x = 42");
        assert_eq!(
            tokens,
            vec![
                Token::Let,
                Token::Newline,
                Token::Identifier("x".to_string()),
                Token::Equals,
                Token::Integer(42),
            ]
        );
    }

    #[test]
    fn test_comments_skipped() {
        let tokens = tokenize("let x = 42 // comment\nlet y = 10");
        assert_eq!(
            tokens,
            vec![
                Token::Let,
                Token::Identifier("x".to_string()),
                Token::Equals,
                Token::Integer(42),
                Token::Newline,
                Token::Let,
                Token::Identifier("y".to_string()),
                Token::Equals,
                Token::Integer(10),
            ]
        );
    }

    #[test]
    fn test_function_call_syntax() {
        let tokens = tokenize("compose (tz 0.08) footOrigin");
        assert_eq!(
            tokens,
            vec![
                Token::Identifier("compose".to_string()),
                Token::LeftParen,
                Token::Identifier("tz".to_string()),
                Token::Float(0.08),
                Token::RightParen,
                Token::Identifier("footOrigin".to_string()),
            ]
        );
    }

    #[test]
    fn test_dot_access() {
        let tokens = tokenize("std.twoAxisGimbal");
        assert_eq!(
            tokens,
            vec![
                Token::Identifier("std".to_string()),
                Token::Dot,
                Token::Identifier("twoAxisGimbal".to_string()),
            ]
        );
    }

    #[test]
    fn test_binary_operations() {
        let tokens = tokenize("x + y - z");
        assert_eq!(
            tokens,
            vec![
                Token::Identifier("x".to_string()),
                Token::Plus,
                Token::Identifier("y".to_string()),
                Token::Minus,
                Token::Identifier("z".to_string()),
            ]
        );
    }

    #[test]
    fn test_let_binding() {
        let tokens = tokenize("let name = value");
        assert_eq!(
            tokens,
            vec![
                Token::Let,
                Token::Identifier("name".to_string()),
                Token::Equals,
                Token::Identifier("value".to_string()),
            ]
        );
    }

    #[test]
    fn test_function_definition() {
        let tokens = tokenize("let f = fun x y -> module ->");
        assert_eq!(
            tokens,
            vec![
                Token::Let,
                Token::Identifier("f".to_string()),
                Token::Equals,
                Token::Fun,
                Token::Identifier("x".to_string()),
                Token::Identifier("y".to_string()),
                Token::Arrow,
                Token::Module,
                Token::Arrow,
            ]
        );
    }

    #[test]
    fn test_negative_numbers_in_application() {
        // Test that negative numbers are parsed correctly in function applications
        let tokens = tokenize("tx -0.05 pop");
        // Should be: Identifier("tx"), Float(-0.05), Pop
        // NOT: Identifier("tx"), Minus, Float(0.05), Pop
        println!("Tokens for 'tx -0.05 pop': {:?}", tokens);
        assert_eq!(tokens.len(), 3);
        assert!(matches!(tokens[0], Token::Identifier(_)));
        // Check if second token is a negative float or minus + positive float
        match &tokens[1] {
            Token::Float(n) => {
                println!("  Got Float({})", n);
                assert_eq!(*n, -0.05, "Expected -0.05 as single Float token");
            }
            Token::Minus => {
                panic!("ERROR: '-0.05' was tokenized as Minus + Float instead of single Float(-0.05)");
            }
            other => {
                panic!("Unexpected token: {:?}", other);
            }
        }
        assert!(matches!(tokens[2], Token::Pop));
    }
}
