use super::*;

mod nb {
    use super::{Error, Instance, Rx, Serial, Tx};
    use embedded_hal_nb::serial::ErrorKind;
    use embedded_hal_nb::{serial, serial::ErrorType};

    impl embedded_hal_nb::serial::Error for Error {
        fn kind(&self) -> ErrorKind {
            match self {
                Error::Overrun => ErrorKind::Overrun,
                Error::FrameFormat => ErrorKind::FrameFormat,
                Error::Parity => ErrorKind::Parity,
                Error::Noise => ErrorKind::Noise,
                Error::Other => ErrorKind::Other,
            }
        }
    }

    impl<USART: Instance, Otype> ErrorType for Tx<USART, Otype> {
        type Error = Error;
    }

    impl<USART: Instance> ErrorType for Rx<USART> {
        type Error = Error;
    }

    impl<USART: Instance, Otype> ErrorType for Serial<USART, Otype> {
        type Error = Error;
    }

    impl<USART: Instance, Otype> serial::Write<u8> for Tx<USART, Otype> {
        fn write(&mut self, word: u8) -> nb::Result<(), Self::Error> {
            self.write_u8(word)?;
            Ok(())
        }

        fn flush(&mut self) -> nb::Result<(), Self::Error> {
            self.flush()
        }
    }

    impl<USART: Instance, Otype> serial::Write<u16> for Tx<USART, Otype> {
        fn write(&mut self, word: u16) -> nb::Result<(), Self::Error> {
            self.write_u16(word)
        }

        fn flush(&mut self) -> nb::Result<(), Self::Error> {
            self.flush()
        }
    }

    impl<USART: Instance> serial::Read<u8> for Rx<USART> {
        fn read(&mut self) -> nb::Result<u8, Self::Error> {
            self.read()
        }
    }

    impl<USART: Instance> serial::Read<u16> for Rx<USART> {
        fn read(&mut self) -> nb::Result<u16, Self::Error> {
            self.read_u16()
        }
    }

    impl<USART: Instance, Otype> serial::Write<u8> for Serial<USART, Otype> {
        fn write(&mut self, word: u8) -> nb::Result<(), Self::Error> {
            self.tx.write_u8(word).unwrap();
            Ok(())
        }

        fn flush(&mut self) -> nb::Result<(), Self::Error> {
            self.tx.flush().unwrap();
            Ok(())
        }
    }

    impl<USART: Instance, Otype> serial::Write<u16> for Serial<USART, Otype> {
        fn write(&mut self, word: u16) -> nb::Result<(), Self::Error> {
            self.tx.write_u16(word).unwrap();
            Ok(())
        }

        fn flush(&mut self) -> nb::Result<(), Self::Error> {
            self.tx.flush().unwrap();
            Ok(())
        }
    }

    impl<USART: Instance, Otype> serial::Read<u8> for Serial<USART, Otype> {
        fn read(&mut self) -> nb::Result<u8, Error> {
            self.rx.read()
        }
    }

    impl<USART: Instance, Otype> serial::Read<u16> for Serial<USART, Otype> {
        fn read(&mut self) -> nb::Result<u16, Error> {
            self.rx.read_u16()
        }
    }
}

mod io {
    use super::super::{Error, Instance, Rx, Serial, Tx};
    use embedded_io::{Read, Write};

    impl embedded_io::Error for Error {
        // TODO: fix error conversion
        fn kind(&self) -> embedded_io::ErrorKind {
            embedded_io::ErrorKind::Other
        }
    }

    impl<USART: Instance, Otype> embedded_io::ErrorType for Serial<USART, Otype> {
        type Error = Error;
    }

    impl<USART: Instance, Otype> embedded_io::ErrorType for Tx<USART, Otype> {
        type Error = Error;
    }

    impl<USART: Instance> embedded_io::ErrorType for Rx<USART> {
        type Error = Error;
    }

    // For a non-empty buffer, embedded-io must wait for the first byte. After
    // that, return the short count as soon as the USART would block again.
    fn transfer(
        len: usize,
        mut try_byte: impl FnMut(usize) -> nb::Result<(), Error>,
    ) -> Result<usize, Error> {
        let mut count = 0;
        while count < len {
            match try_byte(count) {
                Ok(()) => count += 1,
                Err(nb::Error::WouldBlock) if count == 0 => continue,
                Err(nb::Error::WouldBlock) => break,
                Err(nb::Error::Other(e)) => return Err(e),
            }
        }
        Ok(count)
    }

    impl<USART: Instance> Read for Rx<USART> {
        fn read(&mut self, bytes: &mut [u8]) -> Result<usize, Self::Error> {
            transfer(bytes.len(), |i| {
                bytes[i] = self.read()?;
                Ok(())
            })
        }
    }

    impl<USART: Instance, Otype> Write for Tx<USART, Otype> {
        fn write(&mut self, bytes: &[u8]) -> Result<usize, Self::Error> {
            transfer(bytes.len(), |i| self.write_u8(bytes[i]))
        }

        fn flush(&mut self) -> Result<(), Self::Error> {
            self.bflush()?;
            Ok(())
        }
    }

    impl<USART: Instance, Otype> Read for Serial<USART, Otype>
    where
        Rx<USART>: Read<Error = Error>,
    {
        fn read(&mut self, bytes: &mut [u8]) -> Result<usize, Self::Error> {
            Read::read(&mut self.rx, bytes)
        }
    }

    impl<USART: Instance, Otype> Write for Serial<USART, Otype>
    where
        Tx<USART>: Write<Error = Error>,
    {
        fn write(&mut self, bytes: &[u8]) -> Result<usize, Self::Error> {
            self.tx.write(bytes)
        }

        fn flush(&mut self) -> Result<(), Self::Error> {
            Write::flush(&mut self.tx)
        }
    }

    #[cfg(test)]
    mod tests {
        use super::{transfer, Error};
        use nb::Error::{Other, WouldBlock};

        #[test]
        fn waits_only_for_the_first_byte() {
            let mut polls = [
                (0, Err(WouldBlock)),
                (0, Err(WouldBlock)),
                (0, Ok(())),
                (1, Ok(())),
                (2, Err(WouldBlock)),
            ]
            .into_iter();
            let count = transfer(3, |i| {
                let (expected, result) = polls.next().unwrap();
                assert_eq!(i, expected);
                result
            })
            .unwrap();
            assert_eq!(count, 2);
            assert!(polls.next().is_none());
        }

        #[test]
        fn empty_buffer_skips_the_usart() {
            assert_eq!(transfer(0, |_| unreachable!()).unwrap(), 0);
        }

        #[test]
        fn propagates_usart_errors_while_waiting() {
            let mut polls = [Err(WouldBlock), Err(Other(Error::Overrun))].into_iter();
            let result = transfer(1, |_| polls.next().unwrap());
            assert!(matches!(result, Err(Error::Overrun)));
        }
    }
}
