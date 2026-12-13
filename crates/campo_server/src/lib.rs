pub fn server_name() -> &'static str {
    "campo_server"
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn returns_campo_server_name() {
        assert_eq!(server_name(), "campo_server");
    }
}
