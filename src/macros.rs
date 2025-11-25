// Macro to generate Display implementation for ID types
#[macro_export]
macro_rules! impl_display_for_id {
    ($($id_type:ident),*) => {
        $(
            impl std::fmt::Display for $id_type {
                fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                    write!(f, "{}", self.0)
                }
            }
        )*
    };
}

// Macro to implement Deref and DerefMut for HashMap store types
#[macro_export]
macro_rules! impl_hashmap_deref {
    ($store_type:ty, $key_type:ty, $value_type:ty) => {
        impl std::ops::Deref for $store_type {
            type Target = std::collections::HashMap<$key_type, $value_type>;
            fn deref(&self) -> &Self::Target {
                &self.0
            }
        }

        impl std::ops::DerefMut for $store_type {
            fn deref_mut(&mut self) -> &mut Self::Target {
                &mut self.0
            }
        }
    };
}
