((c-mode
  . ((eglot-server-programs
      . (((c++-mode c-mode)
          . ("clangd" "--query-driver=**/arm-none-eabi-*" "--enable-config"))))
     (c-basic-offset . 4)
     (indent-tabs-mode . nil)))
 (c++-mode
  . ((eglot-server-programs
      . (((c++-mode c-mode)
          . ("clangd" "--query-driver=**/arm-none-eabi-*" "--enable-config"))))
     (c-basic-offset . 4)
     (indent-tabs-mode . nil))))
