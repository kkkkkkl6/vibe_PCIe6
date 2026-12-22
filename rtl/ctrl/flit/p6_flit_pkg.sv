// Types shared by the flit layer blocks.
package p6_flit_pkg;
  // operation on the RX Retry Buffer (p6_flit_rx_buf) for one received flit
  typedef enum logic [2:0] {
    BUF_NONE,
    BUF_PUSH,
    BUF_HOLE,
    BUF_STORE,
    BUF_FILL,
    BUF_PURGE
  } buf_op_e;
endpackage
