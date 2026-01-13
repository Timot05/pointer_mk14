use crate::dsl_token::Token;
use crate::evaluator::{Program, Item, Expr, Literal, InfixOp, LetBinding, Ident, Span, S, Block};
use logos::Logos;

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

    fn parse_module(&mut self) -> Program {
        let mut items = Vec::new();
        loop {
            // Skip any leading whitespace/newlines
            while matches!(self.peek(), Some(&Token::Semicolon)) {
                self.next(); // consume ';'
            }
            
            if let Some(item) = self.parse_item() {
                items.push(item);
            } else {
                break;
            }
        }
        
        Program { items }
    }

    fn parse_item(&mut self) -> Option<Item> {
        match self.peek()? {
            Token::Let => {
                let start = self.tokens.get(self.index).map(|(_, s, _)| *s).unwrap_or(0);
                self.next(); // consume 'let'
                let name_str = self.parse_identifier_string()?;
                let name_span = self.get_current_span();
                let name = Ident { name: name_str, span: name_span };
                self.expect(Token::Equals).ok()?;
                
                // Handle function definition: let name = fun params -> body end
                if let Some(&Token::Fun) = self.peek() {
                    self.next(); // consume 'fun'
                    let param_idents: Vec<_> = std::iter::from_fn(|| {
                        if matches!(self.peek(), Some(&Token::Arrow)) {
                            return None;
                        }
                        let name_str = self.parse_identifier_string()?;
                        let span = self.get_current_span();
                        Some(Ident { name: name_str, span })
                    })
                    .collect();
                    self.expect(Token::Arrow).ok()?;
                    
                    // Parse function body - can be a single expression or a block
                    // Try to parse as a block first (multiple statements), then fall back to expression
                    let body_start = self.tokens.get(self.index).map(|(_, s, _)| *s).unwrap_or(0);
                    let body_expr = if matches!(self.peek(), Some(&Token::LeftBrace)) {
                        // Block: { ... }
                        self.next(); // consume '{'
                        let mut block_items = Vec::new();
                        while !matches!(self.peek(), Some(&Token::RightBrace)) && !matches!(self.peek(), Some(&Token::End)) {
                            if let Some(item) = self.parse_item() {
                                block_items.push(item);
                            } else {
                                break;
                            }
                        }
                        if matches!(self.peek(), Some(&Token::RightBrace)) {
                            self.next(); // consume '}'
                        }
                        // Convert block items to expression
                        if block_items.is_empty() {
                            Expr::Literal(Literal::Unit)
                        } else if block_items.len() == 1 {
                            match &block_items[0] {
                                Item::Expr(e) => e.node.clone(),
                                _ => Expr::Block(Block { items: block_items }),
                            }
                        } else {
                            Expr::Block(Block { items: block_items })
                        }
                    } else {
                        // Single expression - parse until we hit 'end'
                        // We need to collect tokens until 'end', then parse them as an expression
                        // For now, parse a single expression (this works for the user's example)
                        self.parse_expr()?
                    };
                    
                    // Expect 'end' keyword
                    self.expect(Token::End).ok()?;
                    
                    // Build nested lambdas for multiple parameters
                    if let Some(first_param) = param_idents.first() {
                        let body_span = Span { start: body_start, end: self.get_current_span().end };
                        // Build nested lambdas for multiple parameters (curried)
                        let mut lambda_expr = Expr::Lambda(first_param.clone(), Box::new(S { node: body_expr, span: body_span }));
                        for param in param_idents.iter().skip(1).rev() {
                            let inner_span = Span { start: 0, end: 0 };
                            lambda_expr = Expr::Lambda(param.clone(), Box::new(S { node: lambda_expr, span: inner_span }));
                        }
                        let value_span = Span { start, end: self.get_current_span().end };
                        let value = S { node: lambda_expr, span: value_span };
                        let binding = LetBinding { name, value };
                        let binding_span = Span { start, end: self.get_current_span().end };
                        return Some(Item::Let(S { node: binding, span: binding_span }));
                    } else {
                        // No parameters - just return the body as a function that takes unit
                        let body_span = Span { start: body_start, end: self.get_current_span().end };
                        let unit_param = Ident { name: "_".to_string(), span: body_span };
                        let lambda_expr = Expr::Lambda(unit_param, Box::new(S { node: body_expr, span: body_span }));
                        let value_span = Span { start, end: self.get_current_span().end };
                        let value = S { node: lambda_expr, span: value_span };
                        let binding = LetBinding { name, value };
                        let binding_span = Span { start, end: self.get_current_span().end };
                        return Some(Item::Let(S { node: binding, span: binding_span }));
                    }
                }
                
                // Parse the value expression
                let value_expr = self.parse_expr()?;
                let value_span = self.get_current_span();
                let value = S { node: value_expr, span: value_span };
                let binding = LetBinding { name, value };
                let binding_span = Span { start, end: self.get_current_span().end };
                Some(Item::Let(S { node: binding, span: binding_span }))
            }
            Token::Dup => {
                let span = self.get_token_span();
                self.next(); // consume 'dup'
                Some(Item::Dup(span))
            }
            Token::Drop => {
                let span = self.get_token_span();
                self.next(); // consume 'drop'
                Some(Item::Drop(span))
            }
            Token::Swap => {
                let span = self.get_token_span();
                self.next(); // consume 'swap'
                Some(Item::Swap(span))
            }
            Token::Rotate => {
                let span = self.get_token_span();
                self.next(); // consume 'rotate'
                Some(Item::Rotate(span))
            }
            _ => {
                // Try to parse as expression statement
                let expr = self.parse_expr()?;
                let expr_span = self.get_current_span();
                // Consume semicolon if present (but don't require it)
                if self.peek() == Some(&Token::Semicolon) {
                    self.next(); // consume ';'
                }
                Some(Item::Expr(S { node: expr, span: expr_span }))
            }
        }
    }
    
    fn get_current_span(&self) -> Span {
        if let Some((_, start, end)) = self.tokens.get(self.index.saturating_sub(1)) {
            Span { start: *start, end: *end }
        } else {
            Span { start: 0, end: 0 }
        }
    }
    
    fn get_token_span(&self) -> Span {
        if let Some((_, start, end)) = self.tokens.get(self.index) {
            Span { start: *start, end: *end }
        } else {
            Span { start: 0, end: 0 }
        }
    }
    
    fn program_to_expr(&self, program: &Program) -> Expr {
        // Convert a program to an expression (for lambda bodies)
        // This is a simplification - in reality we might want Block(Program)
        if program.items.is_empty() {
            Expr::Literal(Literal::Unit)
        } else if program.items.len() == 1 {
            match &program.items[0] {
                Item::Expr(e) => e.node.clone(),
                _ => Expr::Literal(Literal::Unit),
            }
        } else {
            Expr::Block(Block { items: program.items.clone() })
        }
    }


    fn parse_expr(&mut self) -> Option<Expr> {
        self.parse_application()
    }
    
    // Parse function application: f arg1 arg2 arg3
    // This handles space-separated function arguments and converts to nested Apply
    fn parse_application(&mut self) -> Option<Expr> {
        let mut func_expr = self.parse_binary_expr()?;
        
        // Collect space-separated arguments
        // Stop at: semicolon, keywords that start statements, assignment, arrows, or end of input
        loop {
            // Check if we should stop collecting arguments
            let should_stop = match self.peek() {
                Some(&Token::Semicolon) => true,
                Some(&Token::Let) | 
                Some(&Token::Module) | 
                Some(&Token::Fun) |
                Some(&Token::Open) |
                Some(&Token::Publish) |
                Some(&Token::Dup) |
                Some(&Token::Drop) |
                Some(&Token::Swap) |
                Some(&Token::Rotate) |
                Some(&Token::End) => true,
                Some(&Token::Equals) |
                Some(&Token::Arrow) => true,
                None => true,
                _ => false,
            };
            
            if should_stop {
                break;
            }
            
            // Try to parse an argument
            let saved_index = self.index;
            if let Some(arg_expr) = self.parse_binary_expr() {
                // Convert to nested Apply: Apply(Apply(f, arg1), arg2)
                let func_span = self.get_current_span();
                let arg_span = self.get_current_span();
                func_expr = Expr::Apply(
                    Box::new(S { node: func_expr, span: func_span }),
                    Box::new(S { node: arg_expr, span: arg_span }),
                );
            } else {
                // Can't parse argument, restore and stop
                self.index = saved_index;
                break;
            }
        }
        
        Some(func_expr)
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
            let left_span = self.get_current_span();
            let right_span = self.get_current_span();
            Expr::Infix {
                op,
                lhs: Box::new(S { node: left, span: left_span }),
                rhs: Box::new(S { node: right, span: right_span }),
            }
        }))
    }

    fn parse_binary_op(&mut self) -> Option<InfixOp> {
        match self.peek()? {
            Token::Plus => {
                self.next();
                Some(InfixOp::Add)
            }
            Token::Minus => {
                self.next();
                Some(InfixOp::Sub)
            }
            _ => {
                // Check for * and / - these might be parsed as identifiers or we need to add tokens
                // For now, just support + and -
                None
            }
        }
    }

    fn parse_unary_expr(&mut self) -> Option<Expr> {
        let tok = self.peek()?.clone();
        match tok {
            Token::LeftParen => {
                self.next(); // consume '('
                // Check if this is empty parentheses () which means Unit
                if matches!(self.peek(), Some(&Token::RightParen)) {
                    self.next(); // consume ')'
                    Some(Expr::Literal(Literal::Unit))
                } else {
                    let expr = self.parse_expr()?;
                    self.expect(Token::RightParen).ok()?;
                    // Paren is just grouping, return the inner expr
                    Some(expr)
                }
            }
            Token::Dot => {
                self.next();
                Some(Expr::StackTop)
            }
            Token::Identifier(name) => {
                let start = self.tokens.get(self.index).map(|(_, s, _)| *s).unwrap_or(0);
                self.next(); // consume identifier
                let end = self.tokens.get(self.index.saturating_sub(1)).map(|(_, _, e)| *e).unwrap_or(0);
                let ident_span = Span { start, end };
                let ident = Ident { name, span: ident_span };
                
                // Check for dot access: obj.field (becomes Path)
                if let Some(&Token::Dot) = self.peek() {
                    self.next(); // consume '.'
                    let field_start = self.tokens.get(self.index).map(|(_, s, _)| *s).unwrap_or(0);
                    let field_name = self.parse_identifier_string()?;
                    let field_end = self.tokens.get(self.index.saturating_sub(1)).map(|(_, _, e)| *e).unwrap_or(0);
                    let field_ident = Ident { name: field_name, span: Span { start: field_start, end: field_end } };
                    return Some(Expr::Path(vec![ident, field_ident]));
                }
                
                Some(Expr::Variable(ident))
            }
            Token::Float(n) => {
                self.next();
                Some(Expr::Literal(Literal::Number(n)))
            }
            Token::Integer(n) => {
                self.next();
                Some(Expr::Literal(Literal::Number(n as f64)))
            }
            Token::String(s) => {
                self.next();
                Some(Expr::Literal(Literal::String(s)))
            }
            _ => None,
        }
    }

    fn parse_identifier_string(&mut self) -> Option<String> {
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

// Display implementations are now in evaluator.rs for the AST types

pub fn parse(input: &str) -> Result<Program, Vec<ParseError>> {
    let mut parser = Parser::new(input);
    let program = parser.parse_module();
    
    if parser.errors.is_empty() {
        Ok(program)
    } else {
        Err(parser.errors)
    }
}

