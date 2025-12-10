use crate::dsl_token::Token;
use logos::Logos;
use std::fmt;

#[derive(Debug, Clone, PartialEq)]
pub enum Expr {
    Identifier(String),
    Number(f64),
    String(String),
    Dot,
    FunctionCall {
        name: String,
        args: Vec<Expr>,
    },
    DotAccess {
        object: Box<Expr>,
        field: String,
    },
    BinaryOp {
        op: BinaryOp,
        left: Box<Expr>,
        right: Box<Expr>,
    },
    Paren(Box<Expr>),
}

#[derive(Debug, Clone, PartialEq)]
pub enum BinaryOp {
    Add,
    Subtract,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Statement {
    Let {
        name: String,
        value: Expr,
    },
    Open {
        name: String,
    },
    Publish {
        name: String,
        service: String,
        url: String,
    },
    FunctionDef {
        name: String,
        params: Vec<String>,
        body: Module,
    },
    Expr(Expr),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Module {
    pub statements: Vec<Statement>,
}

#[derive(Debug, Clone)]
pub struct ParseError {
    pub message: String,
    pub position: usize,
}

pub struct Parser {
    tokens: Vec<(Token, usize, usize)>, // token, start, end
    index: usize,
    errors: Vec<ParseError>,
}

impl Parser {
    pub fn new(input: &str) -> Self {
        let mut lexer = crate::dsl_token::Token::lexer(input);
        let tokens: Vec<_> = std::iter::from_fn(|| {
            let token = lexer.next()?;
            let span = lexer.span();
            match token {
                Ok(tok) => Some((tok, span.start, span.end)),
                Err(()) => None, // Skip error tokens
            }
        })
        .collect();
        
        Self {
            tokens,
            index: 0,
            errors: Vec::new(),
        }
    }

    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.index).map(|(tok, _, _)| tok)
    }

    fn next(&mut self) -> Option<Token> {
        if self.index < self.tokens.len() {
            let token = self.tokens[self.index].0.clone();
            self.index += 1;
            Some(token)
        } else {
            None
        }
    }

    fn expect(&mut self, expected: Token) -> Result<(), ParseError> {
        match self.next() {
            Some(tok) if tok == expected => Ok(()),
            Some(tok) => {
                let pos = self.tokens.get(self.index.saturating_sub(1))
                    .map(|(_, start, _)| *start)
                    .unwrap_or(0);
                Err(ParseError {
                    message: format!("Expected {:?}, found {:?}", expected, tok),
                    position: pos,
                })
            }
            None => {
                let pos = self.tokens.last()
                    .map(|(_, _, end)| *end)
                    .unwrap_or(0);
                Err(ParseError {
                    message: format!("Expected {:?}, found end of input", expected),
                    position: pos,
                })
            }
        }
    }

    fn parse_module(&mut self) -> Module {
        let mut statements = Vec::new();
        loop {
            // Skip any leading whitespace/newlines
            while matches!(self.peek(), Some(&Token::Semicolon)) {
                self.next(); // consume ';'
            }
            
            if let Some(stmt) = self.parse_statement() {
                statements.push(stmt);
            } else {
                break;
            }
        }
        
        Module { statements }
    }

    fn parse_statement(&mut self) -> Option<Statement> {
        match self.peek()? {
            Token::Let => {
                self.next(); // consume 'let'
                let name = self.parse_identifier()?;
                self.expect(Token::Equals).ok()?;
                
                // Handle special cases: let name = open ... or let name = publish ...
                if let Some(&Token::Open) = self.peek() {
                    self.next(); // consume 'open'
                    let lib_name = self.parse_identifier()?;
                    // Store the binding name in Open statement
                    return Some(Statement::Open { name: format!("{}={}", name, lib_name) });
                }
                
                if let Some(&Token::Publish) = self.peek() {
                    self.next(); // consume 'publish'
                    let service = self.parse_string()?;
                    let url = self.parse_string()?;
                    return Some(Statement::Publish { name, service, url });
                }
                
                // Handle function definition: let name = fun params -> module ->
                if let Some(&Token::Fun) = self.peek() {
                    self.next(); // consume 'fun'
                    let params: Vec<_> = std::iter::from_fn(|| {
                        // Parse parameters until we hit ->
                        if matches!(self.peek(), Some(&Token::Arrow)) {
                            return None;
                        }
                        self.parse_identifier()
                    })
                    .collect();
                    self.expect(Token::Arrow).ok()?;
                    // After fun params ->, we expect "module ->" followed by the module body
                    if matches!(self.peek(), Some(&Token::Module)) {
                        self.next(); // consume 'module'
                        self.expect(Token::Arrow).ok()?;
                    }
                    let module = self.parse_module();
                    return Some(Statement::FunctionDef { name, params, body: module });
                }
                
                // Parse the value - use binary_expr directly to avoid collecting args from next statement
                let value = self.parse_binary_expr()?;
                Some(Statement::Let { name, value })
            }
            Token::Open => {
                self.next(); // consume 'open'
                let name = self.parse_identifier()?;
                Some(Statement::Open { name })
            }
            Token::Publish => {
                self.next(); // consume 'publish'
                let service = self.parse_string()?;
                let url = self.parse_string()?;
                // For publish statements, we need to look back for the binding name
                // This is a simplification - in a real parser you'd handle this differently
                let name = "".to_string(); // Will be set by the let binding
                Some(Statement::Publish { name, service, url })
            }
            Token::Fun => {
                // Function definition: let name = fun params -> module ->
                // We need to handle this at the let level
                None
            }
            Token::Module => {
                self.next(); // consume 'module'
                self.expect(Token::Arrow).ok()?;
                let _module = self.parse_module();
                // Return the module as a statement - we might want a Module statement type
                Some(Statement::Expr(Expr::Identifier("module".to_string()))) // Placeholder
            }
            _ => {
                // Try to parse as expression statement
                // Expression statements can be function calls or just expressions
                let expr = self.parse_expr()?;
                // Consume semicolon if present (but don't require it)
                if self.peek() == Some(&Token::Semicolon) {
                    self.next(); // consume ';'
                }
                Some(Statement::Expr(expr))
            }
        }
    }


    fn parse_expr(&mut self) -> Option<Expr> {
        self.parse_application()
    }
    
    // Parse function application: f arg1 arg2 arg3
    // This handles space-separated function arguments
    fn parse_application(&mut self) -> Option<Expr> {
        let mut func = self.parse_binary_expr()?;
        
        // Collect space-separated arguments
        // Stop at: semicolon, keywords that start statements, assignment, arrows, or end of input
        let mut args = Vec::new();
        loop {
            // Check if we should stop collecting arguments
            // We stop at statement boundaries (keywords, semicolons) or operators that can't be arguments
            let should_stop = match self.peek() {
                Some(&Token::Semicolon) => {
                    // Semicolon ends the statement, but we might want to consume it later
                    // For now, stop here - the semicolon will be consumed by parse_statement
                    true
                }
                Some(&Token::Let) | 
                Some(&Token::Module) | 
                Some(&Token::Fun) |
                Some(&Token::Open) |
                Some(&Token::Publish) => {
                    // These keywords start new statements
                    true
                }
                Some(&Token::Equals) |
                Some(&Token::Arrow) => {
                    // These are operators that can't be arguments
                    true
                }
                None => true,
                _ => false,
            };
            
            if should_stop {
                break;
            }
            
            // Try to parse an argument
            let saved_index = self.index;
            if let Some(arg) = self.parse_binary_expr() {
                args.push(arg);
            } else {
                // Can't parse argument, restore and stop
                self.index = saved_index;
                break;
            }
        }
        
        // If we collected arguments, wrap in function call
        if args.is_empty() {
            Some(func)
        } else {
            // Convert func to function name if it's an identifier or dot access
            let name = match func {
                Expr::Identifier(name) => name,
                Expr::DotAccess { object, field } => {
                    // For dot access like std.twoAxisGimbal, convert to string
                    format!("{}.{}", object, field)
                }
                _ => {
                    // If func is not an identifier, we can't make it a function call
                    // This shouldn't happen in normal parsing, but handle it gracefully
                    return Some(func);
                }
            };
            Some(Expr::FunctionCall { name, args })
        }
    }

    fn parse_binary_expr(&mut self) -> Option<Expr> {
        let left = self.parse_unary_expr()?;
        
        // Collect all binary operations and fold them left-associatively
        let ops_and_rights: Vec<_> = std::iter::from_fn(|| {
            let op = self.parse_binary_op()?;
            let right = self.parse_unary_expr()?;
            Some((op, right))
        })
        .collect();
        
        Some(ops_and_rights.into_iter().fold(left, |left, (op, right)| {
            Expr::BinaryOp {
                op,
                left: Box::new(left),
                right: Box::new(right),
            }
        }))
    }

    fn parse_binary_op(&mut self) -> Option<BinaryOp> {
        match self.peek()? {
            Token::Plus => {
                self.next();
                Some(BinaryOp::Add)
            }
            Token::Minus => {
                self.next();
                Some(BinaryOp::Subtract)
            }
            _ => None,
        }
    }

    fn parse_unary_expr(&mut self) -> Option<Expr> {
        let tok = self.peek()?.clone();
        match tok {
            Token::LeftParen => {
                self.next(); // consume '('
                let expr = self.parse_expr()?;
                self.expect(Token::RightParen).ok()?;
                Some(Expr::Paren(Box::new(expr)))
            }
            Token::Dot => {
                self.next();
                Some(Expr::Dot)
            }
            Token::Identifier(name) => {
                self.next(); // consume identifier
                
                // Check for dot access: obj.field
                if let Some(&Token::Dot) = self.peek() {
                    self.next(); // consume '.'
                    let field = self.parse_identifier()?;
                    return Some(Expr::DotAccess {
                        object: Box::new(Expr::Identifier(name)),
                        field,
                    });
                }
                
                // Don't parse parentheses here - let parse_application handle space-separated args
                // Parentheses will be parsed as parenthesized expressions (arguments)
                // Just return the identifier - parse_application will collect space-separated args
                Some(Expr::Identifier(name))
            }
            Token::Float(n) => {
                self.next();
                Some(Expr::Number(n))
            }
            Token::Integer(n) => {
                self.next();
                Some(Expr::Number(n as f64))
            }
            Token::String(s) => {
                self.next();
                Some(Expr::String(s))
            }
            _ => None,
        }
    }

    fn parse_identifier(&mut self) -> Option<String> {
        match self.next()? {
            Token::Identifier(name) => Some(name),
            _ => None,
        }
    }

    fn parse_string(&mut self) -> Option<String> {
        match self.next()? {
            Token::String(s) => Some(s),
            _ => None,
        }
    }
}

impl fmt::Display for BinaryOp {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            BinaryOp::Add => write!(f, "+"),
            BinaryOp::Subtract => write!(f, "-"),
        }
    }
}

impl fmt::Display for Expr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.fmt_indented(f, 0)
    }
}

impl Expr {
    fn fmt_indented(&self, f: &mut fmt::Formatter<'_>, indent: usize) -> fmt::Result {
        let indent_str = "  ".repeat(indent);
        match self {
            Expr::Identifier(name) => write!(f, "{}", name),
            Expr::Number(n) => {
                if n.fract() == 0.0 {
                    write!(f, "{}", *n as i64)
                } else {
                    write!(f, "{}", n)
                }
            }
            Expr::String(s) => write!(f, "\"{}\"", s),
            Expr::Dot => write!(f, "."),
            Expr::FunctionCall { name, args } => {
                if args.is_empty() {
                    write!(f, "{}()", name)
                } else if args.len() == 1 {
                    write!(f, "{}({})", name, args[0])
                } else {
                    write!(f, "{}(\n", name)?;
                    for (i, arg) in args.iter().enumerate() {
                        write!(f, "{}  ", indent_str)?;
                        arg.fmt_indented(f, indent + 1)?;
                        if i < args.len() - 1 {
                            write!(f, ",\n")?;
                        } else {
                            write!(f, "\n")?;
                        }
                    }
                    write!(f, "{})", indent_str)
                }
            }
            Expr::DotAccess { object, field } => {
                write!(f, "{}.{}", object, field)
            }
            Expr::BinaryOp { op, left, right } => {
                write!(f, "(\n{}  ", indent_str)?;
                left.fmt_indented(f, indent + 1)?;
                write!(f, "\n{}  {} ", indent_str, op)?;
                right.fmt_indented(f, indent + 1)?;
                write!(f, "\n{})", indent_str)
            }
            Expr::Paren(expr) => {
                write!(f, "(\n{}  ", indent_str)?;
                expr.fmt_indented(f, indent + 1)?;
                write!(f, "\n{})", indent_str)
            }
        }
    }
}

impl fmt::Display for Statement {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.fmt_indented(f, 0)
    }
}

impl Statement {
    fn fmt_indented(&self, f: &mut fmt::Formatter<'_>, indent: usize) -> fmt::Result {
        let indent_str = "  ".repeat(indent);
        match self {
            Statement::Let { name, value } => {
                write!(f, "let {} = ", name)?;
                value.fmt_indented(f, indent)?;
                Ok(())
            }
            Statement::Open { name } => {
                // Handle both "open lib" and "let name = open lib" formats
                if name.contains('=') {
                    let parts: Vec<&str> = name.split('=').collect();
                    if parts.len() == 2 {
                        write!(f, "let {} = open {}", parts[0], parts[1])
                    } else {
                        write!(f, "open {}", name)
                    }
                } else {
                    write!(f, "open {}", name)
                }
            }
            Statement::Publish { name, service, url } => {
                if name.is_empty() {
                    write!(f, "publish \"{}\" \"{}\"", service, url)
                } else {
                    write!(f, "let {} = publish \"{}\" \"{}\"", name, service, url)
                }
            }
            Statement::FunctionDef { name, params, body } => {
                write!(f, "let {} = fun ", name)?;
                for (i, param) in params.iter().enumerate() {
                    if i > 0 {
                        write!(f, " ")?;
                    }
                    write!(f, "{}", param)?;
                }
                write!(f, " ->\n{}  module ->\n", indent_str)?;
                body.fmt_indented(f, indent + 1)?;
                Ok(())
            }
            Statement::Expr(expr) => expr.fmt_indented(f, indent),
        }
    }
}

impl fmt::Display for Module {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.fmt_indented(f, 0)
    }
}

impl Module {
    fn fmt_indented(&self, f: &mut fmt::Formatter<'_>, indent: usize) -> fmt::Result {
        let indent_str = "  ".repeat(indent);
        for (i, stmt) in self.statements.iter().enumerate() {
            if i > 0 {
                write!(f, "\n")?;
            }
            write!(f, "{}", indent_str)?;
            stmt.fmt_indented(f, indent)?;
        }
        Ok(())
    }
}

pub fn parse(input: &str) -> Result<Module, Vec<ParseError>> {
    let mut parser = Parser::new(input);
    let module = parser.parse_module();
    
    if parser.errors.is_empty() {
        Ok(module)
    } else {
        Err(parser.errors)
    }
}

